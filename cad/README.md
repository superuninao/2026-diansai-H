# 3D 参数化整车装配模型（`cad/`）

本目录提供 **2026 电赛 H 题省一实车** 的完整 1:1 参数化 B-Rep 3D CAD 装配体，可直接用 SolidWorks、Fusion 360、Inventor、FreeCAD、Onshape 或 Build123d 打开、测量与二次改型，避免直接暴露实拍杂乱桌面同时让复刻同学 100% 看清每一处机械配合。

## 1. 目录内容

| 文件 | 说明 |
|---|---|
| [`26h_vehicle_assembly.step`](26h_vehicle_assembly.step) | ISO-10303 `.STEP` 多色装配体（63 个命名实体，XCAF 保留颜色），已通过 OpenCASCADE 全项体检 |
| [`build_26h_vehicle_cad.py`](build_26h_vehicle_cad.py) | 唯一源码（Build123d 参数化建模脚本，内置四连杆闭合与行程范围断言） |
| [`26h_vehicle_assembly_views.png`](26h_vehicle_assembly_views.png) | 正视 / 侧视 / 俯视 / 等轴测四视图工程预览 |
| [`blender/`](blender/README.md) | **可选附件**：Blender 4.0 实车外观精模（`.blend` + `bpy` 脚本 + Cycles 影棚渲染图，不影响原 `.step` 工程文件） |

## 2. 实机精确尺寸与四连杆几何验证

| 结构参数 | 标称尺寸 | 来源 / 说明 |
|---|---:|---|
| 轮趣单层三轮底盘 | `320 × 240 mm`（底轮高 `66 mm`） | 满足赛题 `≤ 350 × 250 mm`，后置双驱橡胶轮（Ø65 mm）+ 前置万向轮 |
| 步进电机轴心高 $H_{\text{axis}}$ | `31.0 mm` | 42 支架底座顶面至张大头 X42S 输出轴心 |
| 主动曲柄中心距 $L_1$ | `35.0 mm` | 5 mm 抱紧式法兰联轴器轴心 → 曲柄销 |
| 黑色连杆中心距 $L_2$ | `55.5 mm` | 曲柄销 → 白色 3D 打印管端套筒铰接销 |
| 顶端铰接销 → 管道中心偏置 $h_{\text{top}}$ | `13.0 mm` | 最大行程 `57.1 mm`（最低 `77.4 mm` ~ 最高 `134.5 mm`） |
| 4 分剖开 PPR 摆杆长度 $L_{\text{beam}}$ | `250.0 mm` | OD `20.0 mm` / ID `14.4 mm`，内壁绿色对比槽 + 厘米刻度尺 + Ø10 mm 钢球 |
| 双 K230 俯视龙门架高度 | `Z = 270 mm`（高出管心 `~142 mm`） | 居中对准管道 `0 cm` 处，并排架设主控视觉 K230 与独立图传 K230 |

### 为什么 `26h.py` 的电机限幅是 `-8° ~ +12°`？
按实机精确四连杆几何（$L_1 = 35\text{ mm}, L_{\text{beam}} = 250\text{ mm}$），曲柄在水平基准（$\phi_0 = -20^\circ$）附近微动时的机械减速比为：
$$\frac{\Delta \theta_{\text{管}}}{\Delta \phi_{\text{电机}}} \approx \frac{L_1}{L_{\text{beam}}} = \frac{35}{250} = 0.14 \quad (\text{约 } 7.14:1 \text{ 机械减速})$$
因此电机 `[-8°, +12°]` 精确对应 PPR 管道 **`[-0.97°, +1.57°]`** 倾角，既保证钢球细腻可控、又大幅降低步进最小步距角带来的抖动。

## 3. OpenCASCADE 装配体体检结果（`gemcad_check_step`）

- **总外形包络**：`320.0 × 240.0 × 284.5 mm`（STEP 体积 `986 KB`）
- **有效实体数**：`63 / 63`（`invalid_solid_count = 0`，`open_shell_count = 0`）
- **干涉检测**：`interference_free = True`（`colliding_pair_count = 0`，`max_interference_volume_mm3 = 0.0`）
- **机械连通性**：`mechanically_connected = True`（`connected_component_count = 1`，无任何悬空件）

## 4. 本地重新生成模型与交互仿真

```bash
# 重新运行 Build123d 脚本（需安装 build123d>=0.12）
python cad/build_26h_vehicle_cad.py
```

若想在浏览器中**实时拖拽观察四连杆联动与 `26h.py` 滚球闭环仿真**，请直接打开 [`../simulation/interactive_3d_sim.html`](../simulation/interactive_3d_sim.html)（零外部依赖，离线可跑）。
