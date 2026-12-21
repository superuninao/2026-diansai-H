"""
H problem - K230 competition wireless video transmitter

Board: 01Studio CanMV K230 standard edition
Firmware: v1.4-41-g273db2e

Save this file as main.py on the K230 SD card for power-on execution.
The program waits for the Windows 2.4 GHz hotspot, starts a 1280x720 H.264
RTSP stream, and keeps streaming until power-off or an error causes a reboot.
"""

import os
import sys
import time
import network
import machine
import uctypes
import media.rtspserver as rtsp_module
from media.media import MediaManager
from media.vencoder import StreamData


WIFI_SSID = "YOUR_WIFI_SSID"
WIFI_PASSWORD = "YOUR_WIFI_PASSWORD"

BOOT_SETTLE_DELAY_S = 8
WIFI_RETRY_INTERVAL_S = 30
WIFI_STATUS_INTERVAL_S = 10
STATUS_PRINT_INTERVAL_S = 5
ERROR_REBOOT_DELAY_S = 2
VIDEO_FPS = 30

RTSP_SESSION = "test"
RTSP_PORT = 8554


rtsp_module.sys = sys


def safe_ifconfig(wlan):
    try:
        return wlan.ifconfig()
    except BaseException:
        return ("0.0.0.0", "", "", "")


def request_wifi_connect(wlan, attempt, elapsed_s):
    print(
        "Connecting to Wi-Fi... attempt",
        attempt,
        "elapsed",
        int(elapsed_s),
        "s"
    )

    try:
        wlan.connect(WIFI_SSID, WIFI_PASSWORD)
        return True
    except BaseException as e:
        print("Wi-Fi connect command failed:", e)
        return False


class CompetitionRtspServer(rtsp_module.RtspServer):
    def _do_rtsp_stream(self):
        """
        Send monotonic timestamps and repeat SPS/PPS before every I-frame.

        CanMV's encoder emits the H.264 header at stream startup. Caching and
        repeating it lets a recorder that joins the long-running RTSP stream
        start decoding at the next I-frame instead of missing SPS/PPS.
        """
        frame_index = 0
        h264_header = None

        try:
            stream_data = StreamData()

            while self.start_stream:
                os.exitpoint()
                self.encoder.GetStream(self.venc_chn, stream_data)

                timestamp_ms = 1000 + (frame_index * 1000) // VIDEO_FPS

                for pack_idx in range(0, stream_data.pack_cnt):
                    encoded_data = bytes(
                        uctypes.bytearray_at(
                            stream_data.data[pack_idx],
                            stream_data.data_size[pack_idx]
                        )
                    )

                    stream_type = stream_data.stream_type[pack_idx]

                    if stream_type == self.encoder.STREAM_TYPE_HEADER:
                        h264_header = encoded_data

                    elif (
                        stream_type == self.encoder.STREAM_TYPE_I
                        and h264_header is not None
                    ):
                        self.rtspserver.rtspserver_sendvideodata(
                            self.session_name,
                            h264_header,
                            len(h264_header),
                            timestamp_ms
                        )

                    self.rtspserver.rtspserver_sendvideodata(
                        self.session_name,
                        encoded_data,
                        stream_data.data_size[pack_idx],
                        timestamp_ms
                    )

                self.encoder.ReleaseStream(self.venc_chn, stream_data)
                frame_index += 1

        except KeyboardInterrupt as e:
            print("RTSP streaming thread stopped by user:", e)

        except BaseException as e:
            sys.print_exception(e)

        finally:
            self.runthread_over = True
            print("_do_rtsp_stream over")


def connect_wifi_forever():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)

    print("=== H26 K230 competition wireless video ===")
    print("Wi-Fi mode: STA")
    print("SSID:", WIFI_SSID)
    print("Waiting for the 2.4 GHz hotspot...")
    time.sleep(BOOT_SETTLE_DELAY_S)

    attempt = 0
    start_time = time.time()
    last_connect_time = start_time - WIFI_RETRY_INTERVAL_S
    last_status_time = start_time

    while not wlan.isconnected():
        os.exitpoint()
        now = time.time()
        elapsed_s = now - start_time

        if now - last_connect_time >= WIFI_RETRY_INTERVAL_S:
            attempt += 1
            request_wifi_connect(wlan, attempt, elapsed_s)
            last_connect_time = now

        if now - last_status_time >= WIFI_STATUS_INTERVAL_S:
            print(
                "Waiting for Wi-Fi:",
                int(elapsed_s),
                "seconds elapsed; next connect attempt in",
                max(0, int(WIFI_RETRY_INTERVAL_S - (now - last_connect_time))),
                "seconds"
            )
            last_status_time = now

        time.sleep(1)

    while wlan.ifconfig()[0] == "0.0.0.0":
        os.exitpoint()
        time.sleep_ms(200)

    ip, mask, gateway, dns = safe_ifconfig(wlan)
    print("PASS: Wi-Fi connected")
    print("Network information:", (ip, mask, gateway, dns))
    return wlan


def stop_media_pipeline(server):
    print("Stopping RTSP streaming thread...")
    server.start_stream = False

    while not server.runthread_over:
        time.sleep(0.1)

    print("RTSP streaming thread stopped")
    server.runthread_over = False

    print("Stopping camera and H.264 encoder...")
    server.sensor.stop()
    del server.link
    server.encoder.Stop(server.venc_chn)
    server.encoder.Destroy(server.venc_chn)
    MediaManager.deinit()
    print("Camera, encoder and media buffers released")


wlan = None
rtsp_server = None
rtsp_started = False
wifi_connected = False
unexpected_error = False

try:
    os.exitpoint(os.EXITPOINT_ENABLE)

    wlan = connect_wifi_forever()
    wifi_connected = True

    print("Starting 1280x720 H.264 RTSP server...")

    rtsp_server = CompetitionRtspServer(
        session_name=RTSP_SESSION,
        port=RTSP_PORT,
        enable_audio=False
    )
    rtsp_server.start()
    rtsp_started = True

    rtsp_url = rtsp_server.get_rtsp_url()
    print("PASS: RTSP server started")
    print("RTSP timestamp: monotonic milliseconds at", VIDEO_FPS, "FPS")
    print("RTSP_URL:", rtsp_url)
    print("PC RTSP transport: UDP (validated for CanMV v1.4)")
    print("Streaming continuously until power-off.")
    print("Use this exact RTSP_URL on the Windows recorder.")
    print("Run record.ps1 with -RtspUrl and keep -RtspTransport udp.")

    elapsed_s = 0

    while True:
        os.exitpoint()
        elapsed_s += 1

        if not wlan.isconnected():
            raise RuntimeError(
                "Wi-Fi disconnected at %d seconds" % elapsed_s
            )

        if rtsp_server.runthread_over:
            raise RuntimeError(
                "RTSP streaming thread stopped at %d seconds" % elapsed_s
            )

        if elapsed_s % STATUS_PRINT_INTERVAL_S == 0:
            ip = safe_ifconfig(wlan)[0]
            print(
                "Streaming:",
                elapsed_s,
                "seconds, IP:",
                ip
            )

        time.sleep(1)

except KeyboardInterrupt:
    print("Competition wireless video stopped by user")

except BaseException as e:
    unexpected_error = True
    print("Competition wireless video error:", e)

finally:
    if rtsp_started:
        try:
            stop_media_pipeline(rtsp_server)
        except BaseException as cleanup_error:
            print("Media cleanup warning:", cleanup_error)

        print("Rebooting to clear the v1.4 native RTSP service...")
        time.sleep_ms(500)
        machine.reset()

    elif unexpected_error and wifi_connected:
        print(
            "RTSP did not start; rebooting in",
            ERROR_REBOOT_DELAY_S,
            "seconds..."
        )
        time.sleep(ERROR_REBOOT_DELAY_S)
        machine.reset()

    elif unexpected_error:
        print("Wi-Fi failed before RTSP start; no automatic soft reboot")

    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
