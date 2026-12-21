"""离线验证脚本（在 PC 上直接运行，无需 MaixCAM2 硬件）：
1. 验证 MSPM0G3507 8 字节协议编解码、伪帧头重同步与负坐标状态上报；
2. 验证 Emm_V5 正/负绝对位置、死区、限幅、清零与急停命令字节序列；
3. 验证 process_host_commands 状态机（任务 2~6、重复 START(6)、STOP 平滑回中 vs 急停、防误动守卫）；
4. 验证 60Hz Alpha-Beta 观测器、长丢球恢复零速度尖峰与任务 3/6 全流程；
5. 用合成钢球+水平管道+强反光图像测试 OpenCV BallVision 精度、全 ROI 跨端重捕获与速度。
"""

import time

import cv2
import numpy as np

import main_maixcam2 as m


class FakeUart:
    def __init__(self):
        self.tx = []
        self.rx = bytearray()

    def write(self, data):
        assert isinstance(data, bytes), "UART write must receive bytes"
        self.tx.append(data)

    def read(self):
        if not self.rx:
            return b""
        out = bytes(self.rx)
        self.rx.clear()
        return out


def test_protocol_and_motor():
    frame = m.make_frame(m.TYPE_START_TASK, m.TASK_STATIC_SWING)
    assert len(frame) == 8
    assert frame[:4] == bytes([0xA5, 0x5A, 0x10, 0x03])
    assert frame[7] == m.frame_checksum(frame)

    rx = m.FrameReceiver()
    # 混入噪声字节 + 半包拆分 + 校验错误帧 + 合法 STOP 帧
    stop_frame = m.make_frame(m.TYPE_STOP)
    bad_frame = bytearray(stop_frame)
    bad_frame[7] ^= 0x01
    stream = b"\x00\xA5\xFF" + frame[:3]
    assert rx.feed(stream) == []
    got = rx.feed(frame[3:] + bytes(bad_frame) + stop_frame)
    assert len(got) == 2
    assert got[0] == frame
    assert got[1] == stop_frame

    # 伪帧头 A5 5A 紧邻合法帧：校验失败后必须滑窗重同步，不能吞掉合法帧
    got_resync = rx.feed(b"\xA5\x5A\x00\x00" + stop_frame)
    assert got_resync == [stop_frame], f"False sync swallowed valid frame: {got_resync}"

    u = FakeUart()
    motor = m.EmmV5(u)
    motor.enable()
    assert u.tx[-1] == bytes([1, 0xF3, 0xAB, 0x01, 0x00, 0x6B])
    motor.clear_position()
    assert u.tx[-1] == bytes([1, 0x0A, 0x6D, 0x6B])
    motor.move_absolute(100, speed_rpm=300)
    cmd = u.tx[-1]
    assert cmd == bytes([1, 0xFD, 0x01, 0x01, 0x2C, 250, 0, 0, 0, 100, 0x01, 0x00, 0x6B])
    # 死区过滤：变化 1 脉冲不重发
    before = len(u.tx)
    motor.move_absolute(101, speed_rpm=300)
    assert len(u.tx) == before
    # 负目标编码：direction=0x00，abs(position) 正确编码且限幅到 -MAX_PULSE
    motor.move_absolute(-9999, speed_rpm=300)
    neg_cmd = u.tx[-1]
    assert neg_cmd[1] == 0xFD and neg_cmd[2] == 0x00
    assert int.from_bytes(neg_cmd[6:10], "big") == m.MAX_PULSE
    # 回零命令必须发送
    before_zero = len(u.tx)
    motor.move_absolute(0, speed_rpm=300)
    assert len(u.tx) == before_zero + 1
    # drain_rx 排空回包
    u.rx.extend(b"\x01\xFD\x02\x6B")
    motor.drain_rx()
    assert len(u.rx) == 0
    motor.stop()
    assert u.tx[-1] == bytes([1, 0xFE, 0x98, 0x00, 0x6B])

    # send_status 负位置偏置 (+128) 与耗时封顶 (255) 核验
    ctrl = m.BallController()
    ctrl.position_cm = -5.0
    ctrl.elapsed_ms = 30000
    ctrl.ball_valid = True
    host_u = FakeUart()
    m.send_status(host_u, ctrl)
    st = host_u.tx[-1]
    assert st[:3] == bytes([0xA5, 0x5A, 0x20])
    assert st[4] == 1
    assert st[5] == 78  # -5.0cm * 10 + 128
    assert st[6] == 255  # saturated at 25.5s
    assert st[7] == m.frame_checksum(st)
    print("[PASS] MSPM0 8-byte protocol, false-sync resync & Emm_V5 commands verified.")


def test_host_commands_and_safety():
    host_u = FakeUart()
    motor_u = FakeUart()
    motor = m.EmmV5(motor_u)
    ctrl = m.BallController()
    rx = m.FrameReceiver()

    # 1) IDLE 状态无球超过 BALL_LOST_STOP_MS 绝不能输出电机移动指令
    out_idle = ctrl.update(m.CENTER_X, False, 5000, False, m.CENTER_X)
    assert out_idle is None, f"IDLE must not emit motor command, got {out_idle}"

    # 2) 无球拒绝任务 3，支持任务 2
    host_u.rx.extend(m.make_frame(m.TYPE_START_TASK, m.TASK_STATIC_SWING))
    assert m.process_host_commands(host_u, rx, ctrl, motor, m.CENTER_X, False, 5000)
    assert ctrl.state == m.STATE_IDLE

    # 3) 任务 6 重复 START(6) 静默忽略；STOP 触发平滑回中 move_absolute(0) 而非断力矩 stop()
    target_x = ctrl.cm_to_control_x(1.5)
    host_u.rx.extend(m.make_frame(m.TYPE_START_TASK, m.TASK_ARBITRARY_LAP))
    assert m.process_host_commands(host_u, rx, ctrl, motor, target_x, True, 6000)
    assert ctrl.state == m.STATE_CAPTURE_TARGET
    motor.move_absolute(50)  # 模拟运行中产生偏移
    tx_before_dup = len(motor_u.tx)
    host_u.rx.extend(m.make_frame(m.TYPE_START_TASK, m.TASK_ARBITRARY_LAP))
    assert not m.process_host_commands(host_u, rx, ctrl, motor, target_x, True, 6050)
    assert len(motor_u.tx) == tx_before_dup

    host_u.rx.extend(m.make_frame(m.TYPE_STOP))
    assert m.process_host_commands(host_u, rx, ctrl, motor, target_x, True, 6200)
    assert ctrl.state == m.STATE_ABORTED
    assert motor_u.tx[-1][1] == 0xFD and int.from_bytes(motor_u.tx[-1][6:10], "big") == 0

    # 4) ABORTED 状态下无球超过 BALL_LOST_STOP_MS 绝不能再驱动电机
    ctrl.output_position = 90
    out_aborted = ctrl.update(m.CENTER_X, False, 6500, False, m.CENTER_X)
    assert out_aborted is None, f"ABORTED must not emit motor command, got {out_aborted}"

    # 5) 任务 4 STOP 使用 0xFE 急停
    host_u.rx.extend(m.make_frame(m.TYPE_START_TASK, m.TASK_CENTER_TO_B))
    assert m.process_host_commands(host_u, rx, ctrl, motor, m.CENTER_X, True, 7000)
    host_u.rx.extend(m.make_frame(m.TYPE_STOP))
    assert m.process_host_commands(host_u, rx, ctrl, motor, m.CENTER_X, True, 7300)
    assert motor_u.tx[-1] == bytes([1, 0xFE, 0x98, 0x00, 0x6B])
    print("[PASS] Host command state machine & IDLE/ABORTED safety guards verified.")


def test_controller_60hz():
    ctrl = m.BallController()
    t = 1000
    # 测试任务 6：15 帧在 60Hz 下应约 250ms 锁定任意目标
    target_cm = 2.4
    target_ctrl_x = ctrl.cm_to_control_x(target_cm)
    assert ctrl.start_task(m.TASK_ARBITRARY_LAP, t, target_ctrl_x, True)
    assert ctrl.state == m.STATE_CAPTURE_TARGET
    for i in range(1, 20):
        t += 16
        ctrl.update(target_ctrl_x + (0.2 if i % 2 == 0 else -0.2), True, t, False, target_ctrl_x)
        if ctrl.state == m.STATE_TO_CENTER:
            break
    assert ctrl.state == m.STATE_TO_CENTER, "Task 6 should lock target"
    assert abs(ctrl.locked_target_cm - target_cm) < 0.05
    assert ctrl.elapsed_ms < 400, f"Lock took too long: {ctrl.elapsed_ms}ms"

    # 先给一点偏离让输出非零，再验证短漏检 3 帧 (~50ms) 不触发丢球回平
    t += 20
    perturbed_x = ctrl.cm_to_control_x(target_cm - 1.5)
    out_pert = ctrl.update(perturbed_x, True, t, False, perturbed_x)
    assert out_pert is not None and ctrl.output_position != 0
    prev_out = ctrl.output_position
    for _ in range(3):
        t += 16
        out = ctrl.update(m.CENTER_X, False, t, True, target_ctrl_x)
        assert out is None
        assert not ctrl.lost_returning
    assert ctrl.output_position == prev_out

    # 长丢球 > VISION_TIMEOUT_MS 后恢复：观测器必须干净重初始化（零速度尖峰）
    t += 400
    out_lost = ctrl.update(m.CENTER_X, False, t, False, m.CENTER_X)
    assert ctrl.lost_returning and out_lost is not None
    t += 20
    reappear_x = ctrl.cm_to_control_x(-1.0)
    ctrl.update(reappear_x, True, t, False, reappear_x)
    assert abs(ctrl.velocity_cm_s) < 1e-6, f"Velocity spike after long loss: {ctrl.velocity_cm_s}"

    # 测试任务 3：模拟钢球平滑滚到 +5cm 触发折返，再滚到 -5cm 稳定 300ms 进入 STATE_DONE
    assert ctrl.start_task(m.TASK_STATIC_SWING, t, m.CENTER_X, True)
    assert ctrl.state == m.STATE_TO_POSITIVE
    for k in range(1, 60):
        t += 16
        pos_cm = min(5.0, 5.0 * k / 45.0)
        bx = ctrl.cm_to_control_x(pos_cm)
        ctrl.update(bx, True, t, False, bx)
        if ctrl.state == m.STATE_TO_NEGATIVE:
            break
    assert ctrl.state == m.STATE_TO_NEGATIVE, "Task 3 should switch to -5cm near +5cm"
    for k in range(1, 80):
        t += 16
        pos_cm = max(-5.0, 5.0 - 10.0 * k / 70.0)
        bx = ctrl.cm_to_control_x(pos_cm)
        ctrl.update(bx, True, t, False, bx)
    for _ in range(90):
        t += 16
        ctrl.update(m.NEGATIVE_TARGET_X, True, t, False, m.NEGATIVE_TARGET_X)
        if ctrl.state == m.STATE_DONE:
            break
    assert ctrl.state == m.STATE_DONE, (
        f"Task 3 should finish cleanly at -5cm, state={ctrl.state}, "
        f"theta={ctrl.theta_deg:.2f}, sv={ctrl.stable_velocity_cm_s:.2f}"
    )
    print("[PASS] 60Hz Alpha-Beta observer, long-loss recovery & Tasks 3/6 verified.")


def make_synthetic_frame(ball_x, ball_y, radius=9):
    """生成带水平管道壁、杂散高光干扰和金属反光钢球的 640x480 RGB 测试帧。"""
    img = np.full((m.IMG_H, m.IMG_W, 3), 55, dtype=np.uint8)
    cv2.line(img, (0, m.EXPECTED_Y - 18), (m.IMG_W - 1, m.EXPECTED_Y - 18), (200, 200, 200), 2)
    cv2.line(img, (0, m.EXPECTED_Y + 18), (m.IMG_W - 1, m.EXPECTED_Y + 18), (190, 190, 190), 2)
    cv2.line(img, (40, m.EXPECTED_Y - 5), (600, m.EXPECTED_Y - 5), (120, 120, 120), 1)
    if ball_x is not None:
        bx, by = int(round(ball_x)), int(round(ball_y))
        cv2.circle(img, (bx, by), radius, (115, 118, 120), -1)
        cv2.circle(img, (bx, by), radius, (30, 32, 35), 1)
        cv2.circle(img, (bx - 2, by - 2), max(2, radius // 3), (240, 242, 245), -1)
    return img


def test_opencv_vision():
    vision = m.BallVision()
    positions = list(range(178, 410, 8)) + list(range(406, 174, -8))
    errors = []
    t0 = time.perf_counter()
    for pos in positions:
        frame = make_synthetic_frame(float(pos), m.EXPECTED_Y + 1, radius=9)
        meas = vision.detect_rgb(frame)
        assert meas.valid, f"Failed to detect synthetic steel ball at x={pos}"
        errors.append(abs(meas.raw_image_x - pos))
    dt_ms = (time.perf_counter() - t0) * 1000.0 / len(positions)
    max_err = max(errors)
    assert max_err <= 1.5, f"Detection error too high: {max_err:.2f}px"

    # 跨全管大幅跳变（178 -> 590，超出局部搜索窗 400px，验证全 ROI 重捕获无盲区）
    far_jump = make_synthetic_frame(590.0, m.EXPECTED_Y - 1, radius=9)
    reacquired = False
    for _ in range(12):
        meas_tp = vision.detect_rgb(far_jump)
        if meas_tp.valid and abs(meas_tp.raw_image_x - 590.0) <= 1.5:
            reacquired = True
            break
    assert reacquired, "Failed to reacquire ball across full ROI (178 -> 590)"

    empty = make_synthetic_frame(None, m.EXPECTED_Y)
    meas_empty = vision.detect_rgb(empty)
    assert not meas_empty.valid, "Empty tube falsely detected as ball!"
    print(f"[PASS] OpenCV BallVision verified: max_err={max_err:.2f}px, avg_pc_time={dt_ms:.2f}ms/frame.")


if __name__ == "__main__":
    test_protocol_and_motor()
    test_host_commands_and_safety()
    test_controller_60hz()
    test_opencv_vision()
    print("ALL OFFLINE CHECKS PASSED!")
