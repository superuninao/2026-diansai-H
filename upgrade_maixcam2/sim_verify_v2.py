"""MaixCAM2 v2 离线逻辑单测与非线性物理仿真验证脚本（PC 端直接运行）。

验证内容：
1. 8 字节 MSPM0 协议编解码、伪帧头滑窗重同步与 Emm_V5（ACCEL=0, RPM=20, 88 pulse/deg, 8 pulse 死区）指令核验；
2. LAB 色块视觉（BallTracker）：绿色剖槽管道 + 细长反光干扰 + 立体金属球全管跟踪、跨管重捕获与空管零误报；
3. 第 3 题（0 -> +5 -> -5 cm）非线性物理闭环仿真（含粘滑静/滚摩擦、0.32 °/cm 浅 U 形弯管、30 FPS 量化与视觉延迟，4 组压力工况 4/4 PASS）；
4. 第 4 / 5 / 6 题（0 cm 及 -4 / +4 / -5 cm 任意点 9 帧锁点）15 秒车体起步加速 + 持续弯道离心力 + 颠簸 + 刹车抗扰验证（全程误差 < 1.0 cm）。
"""

import math
import time

import main_maixcam2_v2 as v2

GRAV_BALL_CM_S2 = (5.0 / 7.0) * 980.0  # 实心钢球滚动加速度系数 700 cm/s^2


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


class PipeBallPlant:
    """含粘滑静/滚摩擦、浅 U 形弯管效应与步进物理转速上限的非线性物理对象。"""

    def __init__(self, x0_cm=0.0, bow_true=0.32, bias_true_deg=0.0,
                 static_fric_deg=2.0, roll_fric_deg=0.65,
                 viscous_c=0.14, motor_max_deg_s=35.0):
        self.x = float(x0_cm)
        self.v = 0.0
        self.theta_actual = 0.0
        self.theta_target = 0.0
        self.bow_true = float(bow_true)
        self.bias_true_deg = float(bias_true_deg)
        self.static_fric_deg = float(static_fric_deg)
        self.roll_fric_deg = float(roll_fric_deg)
        self.viscous_c = float(viscous_c)
        self.motor_max_deg_s = float(motor_max_deg_s)

    def step(self, dt_s, ext_accel_cm_s2=0.0, substeps=10):
        h = dt_s / substeps
        for _ in range(substeps):
            # 步进执行器按物理匀速上限（RPM=20 -> ~35°/s）跟踪目标角
            max_dtheta = self.motor_max_deg_s * h
            dtheta = v2.clamp(
                self.theta_target - self.theta_actual, -max_dtheta, max_dtheta
            )
            self.theta_actual += dtheta

            # 浅 U 形弯管有效倾角：管道两端微翘导致球向 0 cm 滑回
            eq_true = self.bow_true * self.x + self.bias_true_deg
            theta_eff = self.theta_actual - eq_true
            a_drive = GRAV_BALL_CM_S2 * math.sin(math.radians(theta_eff)) + ext_accel_cm_s2
            a_static = GRAV_BALL_CM_S2 * math.sin(math.radians(self.static_fric_deg))
            a_roll = GRAV_BALL_CM_S2 * math.sin(math.radians(self.roll_fric_deg))

            if abs(self.v) < 0.05 and abs(a_drive) <= a_static:
                self.v = 0.0
                a = 0.0
            else:
                if abs(self.v) < 0.05:
                    dir_sign = 1.0 if a_drive > 0.0 else -1.0
                    a = a_drive - dir_sign * a_roll
                else:
                    vel_sign = 1.0 if self.v > 0.0 else -1.0
                    a = a_drive - vel_sign * a_roll - self.viscous_c * self.v
                v_next = self.v + a * h
                # 防止滚动摩擦在过零点产生数值抖动
                if self.v * v_next < 0.0 and abs(a_drive) <= a_static:
                    self.v = 0.0
                else:
                    self.v = v_next
            self.x += self.v * h
            # 两端软挡块
            if self.x > 11.5:
                self.x = 11.5
                self.v = min(0.0, -0.2 * self.v)
            elif self.x < -11.5:
                self.x = -11.5
                self.v = max(0.0, -0.2 * self.v)


def quantize_vision_cm(true_x_cm, step_idx):
    """模拟 30 FPS 下的 0.5 px 亚像素融合量化与微小观测抖动。"""
    true_px = v2.cm_to_px(true_x_cm)
    jitter_px = 0.15 * math.sin(step_idx * 1.7)
    quant_px = round((true_px + jitter_px) * 2.0) / 2.0
    return v2.px_to_cm(quant_px)


def test_protocol_motor_and_commands():
    frame = v2.make_frame(v2.TYPE_START_TASK, v2.TASK_STATIC_SWING)
    assert frame == bytes([0xA5, 0x5A, 0x10, 0x03, 0x00, 0x00, 0x00, 0xEC])

    rx = v2.FrameReceiver()
    stop_frame = v2.make_frame(v2.TYPE_STOP)
    got = rx.feed(b"\xA5\x5A\x00\x00" + stop_frame)
    assert got == [stop_frame], f"False header resync failed: {got}"

    mu = FakeUart()
    motor = v2.EmmV5Motor(mu)
    motor.enable()
    assert mu.tx[-1] == bytes([0x01, 0xF3, 0xAB, 0x01, 0x00, 0x6B])
    motor.clear_position()
    assert mu.tx[-1] == bytes([0x01, 0x0A, 0x6D, 0x6B])

    # 验证 ACCEL=0, RPM=20, MOTOR_SIGN=-1, 88 pulses/deg
    # +2.0 deg -> -176 pulses -> dir=0x00, spd=20 (0x0014), acc=0
    assert motor.deg_to_pulses(2.0) == -176
    assert motor.move_absolute_pulses(-176)
    assert mu.tx[-1] == bytes([
        0x01, 0xFD, 0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 176, 0x01, 0x00, 0x6B
    ])
    # 8 pulse 死区过滤
    tx_cnt = len(mu.tx)
    assert not motor.move_absolute_pulses(-170)
    assert len(mu.tx) == tx_cnt
    # 超出 8 pulse 正常下发
    assert motor.move_absolute_pulses(-160)
    assert len(mu.tx) == tx_cnt + 1

    # 主机命令状态机 + 任务 6 平滑回中 vs 任务 4 急停
    hu = FakeUart()
    ctrl = v2.UnifiedTaskController()
    hu.rx.extend(v2.make_frame(v2.TYPE_START_TASK, v2.TASK_ARBITRARY_LAP))
    assert v2.process_host_commands(hu, rx, ctrl, motor, 2.5, True, 1000)
    assert ctrl.state == v2.STATE_CAPTURE_TARGET
    hu.rx.extend(v2.make_frame(v2.TYPE_STOP))
    assert v2.process_host_commands(hu, rx, ctrl, motor, 2.5, True, 1200)
    assert ctrl.state == v2.STATE_ABORTED
    assert mu.tx[-1][1] == 0xFD and int.from_bytes(mu.tx[-1][6:10], "big") == 0

    hu.rx.extend(v2.make_frame(v2.TYPE_START_TASK, v2.TASK_CENTER_TO_B))
    assert v2.process_host_commands(hu, rx, ctrl, motor, 0.0, True, 2000)
    hu.rx.extend(v2.make_frame(v2.TYPE_STOP))
    assert v2.process_host_commands(hu, rx, ctrl, motor, 0.0, True, 2200)
    assert mu.tx[-1] == bytes([0x01, 0xFE, 0x98, 0x00, 0x6B])

    # 状态帧负坐标编码检查
    ctrl.estimator.x_cm = -4.5
    ctrl.ball_valid = True
    ctrl.elapsed_ms = 3700
    v2.send_status(hu, ctrl)
    st = hu.tx[-1]
    assert st[:3] == bytes([0xA5, 0x5A, 0x20])
    assert st[4] == 1 and st[5] == 83 and st[6] == 37
    assert st[7] == v2.frame_checksum(st)
    print("[PASS] v2 protocol, Emm_V5 (ACCEL=0/RPM=20/88ppd/8p deadband) & host commands verified.")


def test_lab_ball_tracker():
    import cv2
    import numpy as np

    def make_green_pipe_frame(ball_px):
        # 绿色哑光剖槽 PPR 管道 + 细长白色反光干扰条（检验长宽比过滤）
        img = np.zeros((v2.IMG_H, v2.IMG_W, 3), dtype=np.uint8)
        img[:, :] = (32, 118, 62)  # 绿色管道背景（LAB A 明显偏负）
        # 细长反光条（60x4 px，长宽比 15 > 2.8，必须被过滤）
        cv2.rectangle(img, (140, 254), (200, 258), (230, 230, 230), -1)
        if ball_px is not None:
            bx = int(round(ball_px))
            by = int(round(v2.EXPECTED_Y))
            cv2.circle(img, (bx, by), 9, (125, 127, 128), -1)
            cv2.circle(img, (bx, by), 9, (45, 46, 47), 1)
            cv2.circle(img, (bx - 2, by - 2), 3, (242, 244, 245), -1)
        return img

    tracker = v2.BallTracker()
    errs = []
    t0 = time.perf_counter()
    scan_positions = list(range(220, 436, 9)) + list(range(432, 218, -9))
    for px in scan_positions:
        det = tracker.detect_rgb(make_green_pipe_frame(px))
        assert det.valid, f"LAB BallTracker missed ball at px={px}"
        errs.append(abs(det.raw_px - px))
    avg_ms = (time.perf_counter() - t0) * 1000.0 / len(scan_positions)
    assert max(errs) <= 1.2, f"LAB tracker error too large: {max(errs):.2f}px"

    # 跨管远距离跳变（局部窗外 -> 自动回退 SEARCH_ROI 重捕获）
    far_px = 520.0
    reacquired = False
    for _ in range(5):
        det = tracker.detect_rgb(make_green_pipe_frame(far_px))
        if det.valid and abs(det.raw_px - far_px) <= 1.2:
            reacquired = True
            break
    assert reacquired, "LAB BallTracker failed to reacquire far ball via full SEARCH_ROI"

    # 空管零误报（忽略细长反光条）
    det_empty = tracker.detect_rgb(make_green_pipe_frame(None))
    assert not det_empty.valid, "False positive on empty green pipe with glare strip!"
    print(f"[PASS] v2 LAB BallTracker verified: max_err={max(errs):.2f}px, avg_pc_time={avg_ms:.2f}ms/frame.")


def run_q3_sim(label, static_fric_deg, roll_fric_deg, bias_true_deg,
               delay_frames, bow_true=0.32):
    plant = PipeBallPlant(
        x0_cm=0.0,
        bow_true=bow_true,
        bias_true_deg=bias_true_deg,
        static_fric_deg=static_fric_deg,
        roll_fric_deg=roll_fric_deg,
    )
    motor = v2.EmmV5Motor(None)
    ctrl = v2.UnifiedTaskController()
    ctrl.start_task(v2.TASK_STATIC_SWING, 0, 0.0, True)

    dt_ms = 33
    dt_s = dt_ms / 1000.0
    obs_queue = [0.0] * max(1, delay_frames)
    done_elapsed = None
    post_done_xs = []

    for step in range(1, 220):  # 最长仿真 7.26 s（含完成后 1.5 s 保持检查）
        now_ms = step * dt_ms
        plant.step(dt_s)
        obs_queue.append(quantize_vision_cm(plant.x, step))
        meas_x = obs_queue.pop(0)

        theta_cmd, fast_rev = ctrl.update(meas_x, True, now_ms, motor.theta_deg)
        if theta_cmd is not None:
            actual_cmd_deg, sent = motor.command_angle(
                theta_cmd, dt_s, fast_reversal=fast_rev
            )
            if sent:
                plant.theta_target = actual_cmd_deg

        if ctrl.state == v2.STATE_DONE:
            if done_elapsed is None:
                done_elapsed = ctrl.elapsed_ms
            post_done_xs.append(plant.x)
            if len(post_done_xs) >= 45:  # 1.5 秒完成后零漂移验证
                break

    assert done_elapsed is not None, (
        f"Q3 [{label}] did not reach DONE! phase={ctrl.q3.phase}, "
        f"x={plant.x:.2f}, v={plant.v:.2f}, px={ctrl.q3.plus_peak_cm:.2f}"
    )
    plus_err = abs(ctrl.q3.plus_peak_cm - 5.0)
    final_err = abs(ctrl.q3.final_x_cm + 5.0)
    post_drift = max(post_done_xs) - min(post_done_xs)
    assert done_elapsed <= 5000, f"Q3 [{label}] timeout: {done_elapsed}ms"
    assert plus_err <= 1.0, f"Q3 [{label}] +5cm err={plus_err:.2f}cm (peak={ctrl.q3.plus_peak_cm:.2f})"
    assert final_err <= 1.0, f"Q3 [{label}] -5cm err={final_err:.2f}cm (fx={ctrl.q3.final_x_cm:.2f})"
    assert post_drift <= 0.15, f"Q3 [{label}] drifted after DONE: {post_drift:.2f}cm"
    print(
        f"  [PASS] Q3 {label}: elapsed={done_elapsed}ms, "
        f"PX={ctrl.q3.plus_peak_cm:.2f}cm (err={plus_err:.2f}), "
        f"FX={ctrl.q3.final_x_cm:.2f}cm (err={final_err:.2f}), "
        f"nudges={ctrl.q3.nudge_count}, post_drift={post_drift:.3f}cm"
    )


def test_estimator_dropout_and_recovery():
    est = v2.BallStateEstimator()
    for i in range(5):
        est.update(0.2 * i, True, 1000 + i * 33)
    assert est.v_cm_s > 4.0, f"Expected positive OLS slope, got {est.v_cm_s}"
    # 短丢 2 帧（66 ms < 120 ms）：惯性外推
    x_pred, v_pred = est.update(0.0, False, 1000 + 5 * 33)
    assert x_pred > 0.8 and v_pred > 3.5
    # 长丢 > 120 ms 后重捕获：历史清空，零速度尖峰
    x_rec, v_rec = est.update(-2.5, True, 1500)
    assert abs(x_rec - (-2.5)) < 1e-6 and abs(v_rec) < 1e-6
    print("[PASS] v2 BallStateEstimator 4-frame OLS, short-miss inertia & long-loss zero-spike verified.")


def test_q3_stress_suite():
    test_estimator_dropout_and_recovery()
    print("[RUN] Q3 nonlinear physics simulation (5 stress cases):")
    run_q3_sim("nominal", static_fric_deg=2.0, roll_fric_deg=0.65, bias_true_deg=0.0, delay_frames=1)
    run_q3_sim("high_fric+bias", static_fric_deg=2.3, roll_fric_deg=0.75, bias_true_deg=0.25, delay_frames=1)
    run_q3_sim("low_fric-bias", static_fric_deg=1.7, roll_fric_deg=0.55, bias_true_deg=-0.30, delay_frames=1)
    run_q3_sim("extra_latency_2f", static_fric_deg=2.0, roll_fric_deg=0.65, bias_true_deg=0.15, delay_frames=2)
    run_q3_sim("bow_mismatch_0.38", static_fric_deg=2.0, roll_fric_deg=0.65, bias_true_deg=0.0, delay_frames=1, bow_true=0.38)


def vehicle_disturbance_accel(t_s):
    """15 秒小车行驶等效沿管惯性扰动加速度（cm/s²）：起步加速 + 弯道持续离心力 + 颠簸 + 刹车。"""
    a = 0.0
    # 起步加速（1.0 ~ 2.4 s）
    if 1.0 <= t_s <= 2.4:
        a += -22.0 * math.sin(math.pi * (t_s - 1.0) / 1.4)
    # 弯道持续离心力（4.0 ~ 7.5 s），出弯突然归零考验 4× 抗积分反伤泄放
    if 4.0 <= t_s <= 7.5:
        a += 28.0
    # 路面颠簸脉冲（9.0 ~ 10.6 s）
    if 9.0 <= t_s <= 10.6:
        a += 18.0 * math.sin(2.0 * math.pi * 2.2 * (t_s - 9.0))
    # 终点减速刹车（12.0 ~ 13.4 s）
    if 12.0 <= t_s <= 13.4:
        a += 24.0 * math.sin(math.pi * (t_s - 12.0) / 1.4)
    return a


def run_hold_sim(task_id, init_cm):
    plant = PipeBallPlant(
        x0_cm=init_cm,
        bow_true=0.32,
        bias_true_deg=0.15,
        static_fric_deg=2.0,
        roll_fric_deg=0.65,
    )
    motor = v2.EmmV5Motor(None)
    # 仿真中模拟真实起步：任务 6 先静止锁点，锁点后发车施加 15 秒行驶扰动
    ctrl = v2.UnifiedTaskController()
    ctrl.start_task(task_id, 0, init_cm, True)
    if task_id != v2.TASK_ARBITRARY_LAP:
        plant.theta_actual = v2.BOW_COMP_DEG_PER_CM * init_cm
        plant.theta_target = plant.theta_actual
        motor.theta_deg = plant.theta_actual

    dt_ms = 33
    dt_s = dt_ms / 1000.0
    drive_start_s = None
    max_err = 0.0

    for step in range(1, 500):  # ~16.5 s
        now_ms = step * dt_ms
        t_s = now_ms / 1000.0
        ext_a = 0.0
        if ctrl.state == v2.STATE_TO_CENTER:
            if drive_start_s is None:
                drive_start_s = t_s
            ext_a = vehicle_disturbance_accel(t_s - drive_start_s)
        else:
            # 任务 6 采集期：保持球静止在初始任意点（模拟手放球静止等待发车）
            plant.v = 0.0
            plant.x = init_cm

        if ctrl.state == v2.STATE_TO_CENTER:
            plant.step(dt_s, ext_accel_cm_s2=ext_a)
        meas_x = quantize_vision_cm(plant.x, step)

        theta_cmd, fast_rev = ctrl.update(meas_x, True, now_ms, motor.theta_deg)
        if theta_cmd is not None:
            actual_cmd_deg, sent = motor.command_angle(
                theta_cmd, dt_s, fast_reversal=fast_rev
            )
            if sent:
                plant.theta_target = actual_cmd_deg

        if ctrl.state == v2.STATE_TO_CENTER:
            if drive_start_s is None:
                drive_start_s = t_s
            err = abs(plant.x - ctrl.target_cm)
            if err > max_err:
                max_err = err
            if (t_s - drive_start_s) >= 15.0:
                break

    assert ctrl.target_locked, f"Task {task_id} failed to lock target!"
    assert max_err < 1.0, (
        f"Task {task_id} (target={init_cm:+.1f}cm) exceeded 1.0 cm: max_err={max_err:.2f}cm"
    )
    print(
        f"  [PASS] Task {task_id} hold (target={ctrl.target_cm:+.2f}cm): "
        f"15s driving max_err={max_err:.2f}cm (<1.0cm)"
    )


def test_hold_suite():
    print("[RUN] Q4/Q5/Q6 15s vehicle disturbance hold simulation:")
    run_hold_sim(v2.TASK_CENTER_LAP, 0.0)
    run_hold_sim(v2.TASK_ARBITRARY_LAP, -4.0)
    run_hold_sim(v2.TASK_ARBITRARY_LAP, 4.0)
    run_hold_sim(v2.TASK_ARBITRARY_LAP, -5.0)


def test_v2_bringup_scripts():
    import cv2
    import numpy as np
    import step1_motor_bench_v2 as s1
    import step2_vision_calib_v2 as s2
    import step3_host_uart_test_v2 as s3

    # step1: motor polarity, pulse conversion & Emm_V5 frame check
    assert s1.deg_to_pulses(2.0) == -176
    cmd = s1.build_move_abs_cmd(-176, speed_rpm=20, accel=0)
    assert cmd == bytes([0x01, 0xFD, 0x00, 0x00, 0x14, 0x00, 0, 0, 0, 176, 0x01, 0x00, 0x6B])
    assert s1.build_stop_cmd() == bytes([0x01, 0xFE, 0x98, 0x00, 0x6B])

    # step2: LAB calib tracker on synthetic steel ball at 0 cm (327 px)
    img = np.zeros((s2.IMG_H, s2.IMG_W, 3), dtype=np.uint8)
    img[:, :] = (32, 118, 62)
    cv2.circle(img, (327, 274), 9, (125, 127, 128), -1)
    cv2.circle(img, (325, 272), 3, (242, 244, 245), -1)
    tr = s2.CalibBallTracker()
    valid, px, cy, radius, metal = tr.detect_rgb(img)
    assert valid and abs(px - 327.0) <= 1.0 and abs(s2.px_to_cm(px)) <= 0.1

    # step3: UART4 handshake probe (START(6) -> CAPTURE_TARGET -> TO_CENTER after 300ms -> STOP)
    probe = s3.UartHandshakeProbe()
    evs = probe.handle_bytes(s3.make_frame(s3.TYPE_START_TASK, 6), 1000)
    assert len(evs) == 1 and "START_TASK,TASK:6" in evs[0]
    assert probe.state == s3.STATE_CAPTURE_TARGET
    hb1 = probe.tick_status_frame(1100)
    assert hb1[3] == s3.STATE_CAPTURE_TARGET
    hb2 = probe.tick_status_frame(1350)
    assert hb2[3] == s3.STATE_TO_CENTER and hb2[4] == 1
    evs_stop = probe.handle_bytes(s3.make_frame(s3.TYPE_STOP), 1500)
    assert len(evs_stop) == 1 and "PARSED STOP" in evs_stop[0]
    assert probe.state == s3.STATE_ABORTED
    print("[PASS] v2 single-file bringup scripts (step1/step2/step3) verified.")


if __name__ == "__main__":
    test_protocol_motor_and_commands()
    test_lab_ball_tracker()
    test_v2_bringup_scripts()
    test_q3_stress_suite()
    test_hold_suite()
    print("ALL MAIXCAM2 V2 SIMULATION & OFFLINE CHECKS PASSED!")
