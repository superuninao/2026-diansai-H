# 无线图传与场外录像回放工具（`tools/` · 覆盖赛题要求 1）

> **重要提醒**：无线图传必须由**独立 K230 / 独立图传模块**运行，严禁与 `firmware/k230_vision/26h.py` 混跑在同一块 K230 上（两者都会独占摄像头与 VB 内存池）。

| 子目录 | 作用 | 使用说明 |
|---|---|---|
| [`wireless_video/`](wireless_video/) | K230 1280×720@30fps H.264 RTSP 发送端 + Windows PowerShell 录制脚本 | 修改 `main.py` 中 `WIFI_SSID` / `WIFI_PASSWORD` 后拷入 SD 卡根目录，详见 [`README_先看我.md`](wireless_video/README_先看我.md) 与 [`换K230连不上_急救流程.md`](wireless_video/换K230连不上_急救流程.md) |
| [`web_record/`](web_record/) | Windows 本机网页录制控制台（Node.js + FFmpeg + ffprobe） | 按题号一键开始/停止录制 `.mkv` 并自动检测分辨率、帧数与时长，详见 [`web_record/README.md`](web_record/README.md) |
