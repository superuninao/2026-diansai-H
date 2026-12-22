"""MaixCAM2 v2 第 3 步双机通信探针：UART4 <-> MSPM0G3507 8 字节协议双向联调。

⚠️ 使用前必做系统设置：
MaixCAM2 出厂默认在 UART4（`A21/A22 -> /dev/ttyS4`）上运行 `Maix Comm Protocol`。
运行本脚本前，必须在 MaixCAM2 屏幕进入：
    Settings -> Communication Protocol -> Disable
否则 `/dev/ttyS4` 会被系统协议服务抢占导致收发乱码或无响应！

接线（115200, 8N1, 3.3V TTL，共地）：
- MaixCAM2 `A21` (UART4_TX) -> MSPM0 `PB7` (UART_RX)
- MaixCAM2 `A22` (UART4_RX) <- MSPM0 `PB6` (UART_TX)
- MaixCAM2 `GND`            -- MSPM0 `GND`

功能（100% 单文件零本地依赖，不接步进电机也可验证整套双机协议）：
1. 持续监听 MSPM0 发来的 8 字节异或帧，解析并打印 `PARSED START_TASK (2..6)` 与 `PARSED STOP`；
2. 每 100 ms 回复一帧合法 `A5 5A 20` STATUS 心跳帧，验证 MSPM0 OLED 立即显示视觉板在线；
3. 开启 `SIMULATE_TASK6_HANDSHAKE = True` 时，收到 `START(6)` 后先回 `STATE_CAPTURE_TARGET (9)`
   约 300 ms 再切 `STATE_TO_CENTER (1), VALID=1`，用于原地核验任务 6 握手发车逻辑。
"""

import time as pytime

HOST_UART_DEV = "/dev/ttyS4"
HOST_UART_PINS = {"A21": "UART4_TX", "A22": "UART4_RX"}
HOST_UART_BAUD = 115200

ENABLE_DISPLAY = True
DISPLAY_INTERVAL_MS = 150
STATUS_INTERVAL_MS = 100
SIMULATE_TASK6_HANDSHAKE = True
SIMULATE_TASK6_LOCK_MS = 300

FRAME_HEAD_1 = 0xA5
FRAME_HEAD_2 = 0x5A
FRAME_SIZE = 8
TYPE_START_TASK = 0x10
TYPE_STOP = 0x11
TYPE_STATUS = 0x20

STATE_IDLE = 0
STATE_TO_CENTER = 1
STATE_TO_POSITIVE = 2
STATE_ABORTED = 7
STATE_CAPTURE_TARGET = 9
STATE_CAR_ONLY = 10

SUPPORTED_TASKS = (2, 3, 4, 5, 6)


def monotonic_ms():
    return pytime.monotonic_ns() // 1_000_000


def frame_checksum(frame):
    v = 0
    for idx in range(FRAME_SIZE - 1):
        v ^= frame[idx]
    return v


def make_frame(frame_type, d0=0, d1=0, d2=0, d3=0):
    frame = bytearray((
        FRAME_HEAD_1,
        FRAME_HEAD_2,
        frame_type & 0xFF,
        d0 & 0xFF,
        d1 & 0xFF,
        d2 & 0xFF,
        d3 & 0xFF,
        0,
    ))
    frame[7] = frame_checksum(frame)
    return bytes(frame)


class FrameReceiver:
    """带伪帧头滑窗重同步的 8 字节协议接收器。"""

    def __init__(self):
        self.buf = bytearray()
        self.bad_checksum_count = 0

    def feed(self, data):
        frames = []
        if not data:
            return frames
        self.buf.extend(data)
        while len(self.buf) >= FRAME_SIZE:
            idx = self.buf.find(bytes((FRAME_HEAD_1, FRAME_HEAD_2)))
            if idx < 0:
                if self.buf and self.buf[-1] == FRAME_HEAD_1:
                    self.buf = self.buf[-1:]
                else:
                    self.buf.clear()
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < FRAME_SIZE:
                break
            cand = bytes(self.buf[:FRAME_SIZE])
            if frame_checksum(cand) == cand[7]:
                frames.append(cand)
                del self.buf[:FRAME_SIZE]
            else:
                self.bad_checksum_count += 1
                del self.buf[:1]
        return frames


class UartHandshakeProbe:
    """纯状态机封装，便于上板实测及 PC 离线单测。"""

    def __init__(self):
        self.receiver = FrameReceiver()
        self.state = STATE_IDLE
        self.task_id = 0
        self.start_ms = 0
        self.rx_ok_count = 0
        self.tx_count = 0
        self.last_event = "WAIT_MSPM0"

    def handle_bytes(self, raw_bytes, now_ms):
        events = []
        for frame in self.receiver.feed(raw_bytes):
            self.rx_ok_count += 1
            ftype = frame[2]
            if ftype == TYPE_START_TASK:
                tid = frame[3]
                if tid in SUPPORTED_TASKS:
                    self.task_id = tid
                    self.start_ms = now_ms
                    if tid == 2:
                        self.state = STATE_CAR_ONLY
                    elif tid == 3:
                        self.state = STATE_TO_POSITIVE
                    elif tid == 6 and SIMULATE_TASK6_HANDSHAKE:
                        self.state = STATE_CAPTURE_TARGET
                    else:
                        self.state = STATE_TO_CENTER
                    ev = "PARSED START_TASK,TASK:%d,STATE:%d,RAW:%s" % (
                        tid, self.state, frame.hex(" ").upper()
                    )
                else:
                    ev = "PARSED START_UNKNOWN,TASK:%d,RAW:%s" % (
                        tid, frame.hex(" ").upper()
                    )
                self.last_event = ev
                events.append(ev)
            elif ftype == TYPE_STOP:
                self.state = STATE_ABORTED
                ev = "PARSED STOP,PREV_TASK:%d,RAW:%s" % (
                    self.task_id, frame.hex(" ").upper()
                )
                self.last_event = ev
                events.append(ev)
            else:
                ev = "PARSED OTHER_TYPE:0x%02X,RAW:%s" % (
                    ftype, frame.hex(" ").upper()
                )
                self.last_event = ev
                events.append(ev)
        return events

    def tick_status_frame(self, now_ms):
        if (self.state == STATE_CAPTURE_TARGET
                and SIMULATE_TASK6_HANDSHAKE
                and (now_ms - self.start_ms) >= SIMULATE_TASK6_LOCK_MS):
            self.state = STATE_TO_CENTER
            self.last_event = "TASK6_SIM_LOCKED -> STATE_TO_CENTER(1)"
        elapsed_ds = (
            min(255, max(0, now_ms - self.start_ms) // 100)
            if self.start_ms > 0 and self.state not in (STATE_IDLE, STATE_ABORTED)
            else 0
        )
        self.tx_count += 1
        return make_frame(TYPE_STATUS, self.state, 1, 128, elapsed_ds)


def run():
    """MaixCAM2 上板运行入口（延迟导入 maix 模块）。"""
    from maix import app, display, err, image, pinmap, uart

    print("NOTICE: 请先确认 Settings -> Communication Protocol -> Disable 已关闭！")
    for pin_name, func_name in HOST_UART_PINS.items():
        err.check_raise(
            pinmap.set_pin_function(pin_name, func_name),
            "Host pinmap failed: %s -> %s" % (pin_name, func_name),
        )
    host_uart = uart.UART(HOST_UART_DEV, HOST_UART_BAUD)
    disp = display.Display() if ENABLE_DISPLAY else None
    probe = UartHandshakeProbe()

    last_tx_ms = monotonic_ms()
    last_disp_ms = last_tx_ms
    print("STEP3_HOST_UART_TEST_READY,DEV:%s,BAUD:%d" % (
        HOST_UART_DEV, HOST_UART_BAUD
    ))

    try:
        while not app.need_exit():
            now_ms = monotonic_ms()
            raw = host_uart.read()
            if raw:
                events = probe.handle_bytes(raw, now_ms)
                for ev in events:
                    print(ev)
                if events:
                    host_uart.write(probe.tick_status_frame(now_ms))
                    last_tx_ms = now_ms

            if (now_ms - last_tx_ms) >= STATUS_INTERVAL_MS:
                host_uart.write(probe.tick_status_frame(now_ms))
                last_tx_ms = now_ms

            if disp is not None and (now_ms - last_disp_ms) >= DISPLAY_INTERVAL_MS:
                canvas = image.Image(320, 240, image.Format.FMT_RGB888)
                c_white = image.Color.from_rgb(255, 255, 255)
                c_green = image.Color.from_rgb(80, 255, 120)
                c_yellow = image.Color.from_rgb(255, 220, 60)
                canvas.draw_string(10, 14, "STEP3 UART4 <-> MSPM0", color=c_green, scale=1.3)
                canvas.draw_string(10, 50, "DEV: %s @ %d" % (HOST_UART_DEV, HOST_UART_BAUD), color=c_white, scale=1.1)
                canvas.draw_string(10, 82, "TASK: Q%d  STATE: %d" % (probe.task_id, probe.state), color=c_yellow, scale=1.2)
                canvas.draw_string(10, 114, "RX_OK:%d  BAD_XOR:%d" % (probe.rx_ok_count, probe.receiver.bad_checksum_count), color=c_white, scale=1.1)
                canvas.draw_string(10, 144, "TX_HB:%d" % probe.tx_count, color=c_white, scale=1.1)
                canvas.draw_string(10, 178, probe.last_event[:36], color=c_green, scale=1.0)
                disp.show(canvas)
                last_disp_ms = now_ms
            pytime.sleep(0.005)
    finally:
        for res in (disp, host_uart):
            if res is not None:
                try:
                    res.close()
                except Exception:
                    pass


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        print("STEP3_HOST_UART_TEST_STOPPED")
