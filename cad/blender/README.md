# Blender 4.0 实车外观精模与影棚渲染附件（`cad/blender/`）

> **说明**：本目录是面向外观展示、答辩配图与细节参考的**独立可选附件**，与上层 [`cad/`](../README.md) 中的参数化 B-Rep 工程文件（[`build_26h_vehicle_cad.py`](../build_26h_vehicle_cad.py)、[`26h_vehicle_assembly.step`](../26h_vehicle_assembly.step)、[`26h_vehicle_assembly_views.png`](../26h_vehicle_assembly_views.png)）完全独立，**不改动也不替代原有工程 CAD**。
>
> **免安装在线 360° 交互预览（支持手机与电脑触摸/鼠标旋转、图层开关、爆炸拆解）**：
> https://superuninao.github.io/2026-diansai-H/blender/

基于省一实车多角度实拍与轮趣 2026 电赛三轮底盘 / 球杆传动件行程图（`31 / 35 / 55.5 / 13 mm`），使用 **Blender 4.0（Python `bpy` + Cycles）** 1:1 建模并补齐了高质感材质、贴图、紧固件与核心走线。

---

## 1. 渲染效果预览

### 英雄 3/4 影棚视角
![英雄 3/4 影棚渲染](renders/01_hero_3q.png)

### 四连杆机构 & 天猛星主控微距特写
![四连杆机构与核心电控微距特写](renders/02_closeup_linkage.png)

### 后侧双 K230 亮屏 + 车尾合页 + X42S 闭环微屏
![后侧双 K230 与 X42S 微屏全景](renders/03_rear_right_3q.png)

### 2×2 影棚工程四视图
![2x2 影棚工程四视图](renders/04_four_views.png)

---

## 2. 目录文件清单

| 文件 / 目录 | 说明 |
|---|---|
| [`viewer.html`](viewer.html) | **零 CDN 纯 WebGL2 交互式 3D 预览页**（支持 6 个预设视角、5 个部件图层显隐、爆炸拆解滑块、线框/暗棚切换，亦支持本地选择 `.glb` 离线打开） |
| [`26h_vehicle_remodel.glb`](26h_vehicle_remodel.glb) | 2.0 MB 标准 glTF 2.0 二进制 3D 模型（227 个独立零件、全部 10 张 PBR 贴图内嵌，可直接用于网页预览、Windows 3D 查看器或 Three.js） |
| [`26h_vehicle_remodel.blend`](26h_vehicle_remodel.blend) | 原生 Blender 4.0 工程文件（已内嵌打包全部贴图，下载后可直接用 Blender 打开查看、打光或做四连杆动画） |
| [`build_26h_blender.py`](build_26h_blender.py) | 整车参数化建模、PBR 材质、三点布光与 Cycles 批量出图 / 四视图拼接源码 |
| [`generate_textures.py`](generate_textures.py) | 程序化高清贴图生成器（平铺厘米刻度尺、天猛星丝印、蓝色载板、双色 0.96" OLED、X42S 小屏、双 K230 实时画面、电池铭牌、迷宫胎纹、QC PASS 标签） |
| [`textures/`](textures/) | `generate_textures.py` 生成的 10 张 PNG 部件贴图 |
| [`renders/`](renders/) | Cycles 成品渲染图（英雄 3/4、四连杆微距、后侧全景、2×2 工程四视图） |

---

## 3. 本地一键重建与重新渲染

需要安装 **Blender 4.0+** 以及 Python `Pillow`：

```bash
# 1. 重新生成 10 张高分辨率部件贴图（可选）
python3 cad/blender/generate_textures.py

# 2. 快速预览渲染（仅输出 3 张主视角）
blender -b --python cad/blender/build_26h_blender.py -- --mode preview

# 3. 完整高清渲染（输出 3 张高清主视角 + 2x2 工程四视图 + 自动打包 .blend）
blender -b --python cad/blender/build_26h_blender.py -- --mode final
```
