# H26 队友版无线图传干净包

这个包只做一件事：K230 发 RTSP 图传，Windows 显示并录制。

它不做图像处理，不用 K230 屏幕，不用帧缓冲，不用旧 IP。

## 文件

```text
main.py        放到 K230 SD 卡根目录，作为上电自动运行程序
record.ps1     Windows 录制脚本
start_record.ps1 队友推荐运行这个，会提示粘贴 RTSP_URL
video\         录像输出目录
```

## 正确流程

### 1. 清理 K230 SD 卡根目录

K230 SD 卡根目录只保留这个包里的 `main.py` 作为比赛图传入口。

如果根目录里还有旧的 `boot.py`、旧 `main.py`、`05_display_record.py`、`06.py`、Q3 图像处理脚本，先移走或改名，不要混用。

### 2. 电脑开启 2.4 GHz 热点

热点必须是：

```text
SSID: YOUR_WIFI_SSID
Password: <YOUR_WIFI_PASSWORD>
```

换 K230 后，建议先关掉 Windows 热点，再重新打开一次。

### 3. K230 断电重上

不要只点 CanMV IDE 的软重启。换板、换热点、连不上时，优先物理断电重上。

串口必须看到：

```text
PASS: Wi-Fi connected
PASS: RTSP server started
RTSP_URL: rtsp://192.168.137.xxx:8554/test
PC RTSP transport: UDP (validated for CanMV v1.4)
```

注意：`192.168.137.xxx` 每块 K230 都可能不一样，必须以当前串口打印为准。

### 4. Windows 录制

推荐运行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File ".\start_record.ps1"
```

然后粘贴 K230 串口当前打印的 `RTSP_URL`。

如果手动运行，也可以：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File ".\record.ps1" -RtspUrl "rtsp://192.168.137.xxx:8554/test" -RtspTransport udp -DurationSeconds 60
```

## 验收

录制结束看到：

```text
PASS: display + recording data checks passed
RECORDED_FILE: ...\video\H26_TEST_xxx.mkv
```

就算通过。

## 换 K230 后连不上怎么办

按这个顺序来，不要跳：

1. 关闭 Windows 热点。
2. K230 断电。
3. 等 5 秒。
4. 重新打开 Windows 热点。
5. K230 上电。
6. 等串口打印新的 `RTSP_URL`。
7. Windows 端重新粘贴新的 `RTSP_URL`，不要用上一块 K230 的旧 IP。

如果 K230 串口没有出现 `PASS: Wi-Fi connected`，问题在 Wi-Fi/热点阶段。

如果 K230 串口已经出现 `PASS: RTSP server started`，但 Windows 录制失败，问题通常是 PC 端用了旧 IP，或者没有用 UDP。

## 禁止事项

- 不要用 TCP，必须 UDP。
- 不要同时打开两个录制/预览程序抢同一路 RTSP。
- 不要把 Q3 图像处理脚本和图传脚本同时当主程序。
- 不要相信旧截图、旧 IP、旧命令；只相信 K230 当前串口打印。
