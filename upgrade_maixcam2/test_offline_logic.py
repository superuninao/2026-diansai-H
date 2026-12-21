"""离线验证脚本（在 PC 上直接运行，无需 MaixCAM2 硬件）：
1. 验证 MSPM0G3507 8 字节协议编解码与碎片流重同步；
2. 验证 Emm_V5 串口命令字节序列完全一致；
3. 验证 60Hz Alpha-Beta 观测器与任务 2~6 状态机逻辑；
4. 用合成钢球+水平管道+强反光图像测试 OpenCV BallVision 精度与速度。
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
    # 回零命令必须发送
    motor.move_absolute(0, speed_rpm=300)
    assert len(u.tx) == before + 1
    motor.stop()
    assert u.tx[-1] == bytes([1, 0xFE, 0x98, 0x00, 0x6B])
    print("[PASS] MSPM0 8-byte protocol & Emm_V5 command bytes verified.")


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

    # 测试短漏检 3 帧 (~50ms) 不触发丢球回平
    prev_out = ctrl.output_position
    for _ in range(3):
        t += 16
        out = ctrl.update(m.CENTER_X, False, t, True, target_ctrl_x)
        assert out is None
        assert not ctrl.lost_returning
    assert ctrl.output_position == prev_out

    # 测试任务 3：模拟钢球平滑滚到 +5cm 触发折返，再滚到 -5cm 稳定 300ms 进入 STATE_DONE
    assert ctrl.start_task(m.TASK_STATIC_SWING, t, m.CENTER_X, True)
    assert ctrl.state == m.STATE_TO_POSITIVE
    # 0.8s 内平滑滚到 +5cm (50 帧 @ 60Hz)
    for k in range(1, 60):
        t += 16
        pos_cm = min(5.0, 5.0 * k / 45.0)
        bx = ctrl.cm_to_control_x(pos_cm)
        ctrl.update(bx, True, t, False, bx)
        if ctrl.state == m.STATE_TO_NEGATIVE:
            break
    assert ctrl.state == m.STATE_TO_NEGATIVE, "Task 3 should switch to -5cm near +5cm"
    # 1.2s 内平滑滚到 -5cm (75 帧 @ 60Hz)
    for k in range(1, 80):
        t += 16
        pos_cm = max(-5.0, 5.0 - 10.0 * k / 70.0)
        bx = ctrl.cm_to_control_x(pos_cm)
        ctrl.update(bx, True, t, False, bx)
    # 在 -5cm 处静止稳定 >= 300ms（等待倾角回平与速度衰减）
    for _ in range(90):
        t += 16
        ctrl.update(m.NEGATIVE_TARGET_X, True, t, False, m.NEGATIVE_TARGET_X)
        if ctrl.state == m.STATE_DONE:
            break
    assert ctrl.state == m.STATE_DONE, (
        f"Task 3 should finish cleanly at -5cm, state={ctrl.state}, "
        f"theta={ctrl.theta_deg:.2f}, sv={ctrl.stable_velocity_cm_s:.2f}"
    )
    print("[PASS] 60Hz Alpha-Beta observer & Tasks 3/6 state machine verified.")


def make_synthetic_frame(ball_x, ball_y, radius=9):
    """生成带水平管道壁、杂散高光干扰和金属反光钢球的 640x480 RGB 测试帧。"""
    img = np.full((m.IMG_H, m.IMG_W, 3), 55, dtype=np.uint8)
    # 模拟透明/金属管道上下两条强水平边缘（经典霍夫圆误检源）
    cv2.line(img, (0, m.EXPECTED_Y - 18), (m.IMG_W - 1, m.EXPECTED_Y - 18), (200, 200, 200), 2)
    cv2.line(img, (0, m.EXPECTED_Y + 18), (m.IMG_W - 1, m.EXPECTED_Y + 18), (190, 190, 190), 2)
    # 模拟管壁中部细亮条纹反光
    cv2.line(img, (40, m.EXPECTED_Y - 5), (600, m.EXPECTED_Y - 5), (120, 120, 120), 1)
    # 画一个带明暗渐变与偏心高光点的金属钢球
    if ball_x is not None:
        bx, by = int(round(ball_x)), int(round(ball_y))
        cv2.circle(img, (bx, by), radius, (115, 118, 120), -1)
        cv2.circle(img, (bx, by), radius, (30, 32, 35), 1)
        cv2.circle(img, (bx - 2, by - 2), max(2, radius // 3), (240, 242, 245), -1)
    return img


def test_opencv_vision():
    vision = m.BallVision()
    # 1) 连续平滑滚动轨迹测试（模拟 60Hz 下最高 ~22cm/s 滚动，每帧约 8px）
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

    # 2) 突然大幅跳变（模拟人工搬球或短遮挡后重捕获）应在 <= 5 帧内重新锁定
    teleported = make_synthetic_frame(380.0, m.EXPECTED_Y - 2, radius=9)
    reacquired = False
    for _ in range(6):
        meas_tp = vision.detect_rgb(teleported)
        if meas_tp.valid and abs(meas_tp.raw_image_x - 380.0) <= 1.5:
            reacquired = True
            break
    assert reacquired, "Failed to reacquire ball after sudden jump"

    # 3) 测试无球画面不会误把水平管壁当成钢球
    empty = make_synthetic_frame(None, m.EXPECTED_Y)
    meas_empty = vision.detect_rgb(empty)
    assert not meas_empty.valid, "Empty tube falsely detected as ball!"
    print(f"[PASS] OpenCV BallVision verified: max_err={max_err:.2f}px, avg_pc_time={dt_ms:.2f}ms/frame.")


if __name__ == "__main__":
    test_protocol_and_motor()
    test_controller_60hz()
    test_opencv_vision()
    print("ALL OFFLINE CHECKS PASSED!")
