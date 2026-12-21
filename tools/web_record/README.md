# H26 网页录制控制台

这是 Windows 本机网页控制台，用于按题手动开始/停止录制 K230 RTSP 图传。

## 运行方法

在 PowerShell 中运行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File ".\tools\web_record\start.ps1"
```

浏览器会打开：

```text
http://127.0.0.1:8765
```

关闭启动它的 PowerShell 窗口即可停止网页控制台。

## 使用流程

1. K230 运行稳定图传 `main.py`。
2. 串口看到：

```text
PASS: RTSP server started
RTSP_URL: rtsp://192.168.137.xxx:8554/test
```

3. 把这个 `RTSP_URL` 填到网页顶部。
4. 点击“选择文件夹”，选择录像保存目录。
5. 每一问点击“开始录制”，完成后点击“停止录制”。

录像文件名类似：

```text
Q1_20260801_153012.mkv
Q2_20260801_153425.mkv
```

停止后后台会自动调用 `ffprobe`，页面“最近录像”会显示分辨率、帧数和时长。

## 稳定性规则

- 一次只允许录制一问，避免多个 RTSP 客户端抢 K230。
- 固定使用 UDP，不使用 TCP。
- K230 端不要开图显、帧缓冲或图像处理。
- 换 K230 后必须重新复制串口打印的 `RTSP_URL`。
- 如果开始录制失败，先确认 K230 串口已经出现 `PASS: RTSP server started`。

## 依赖

电脑需要能在 PowerShell 中找到：

```powershell
node
ffmpeg
ffprobe
```

当前电脑已检测到这些命令。

