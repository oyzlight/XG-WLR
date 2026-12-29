> [← 返回仓库主页](../../README.md) · [SolidWorks 总装与 44 件 STEP 包](../01_SolidWorks_最终优化版/README.md) · [配图与爆炸视频](../03_配图与爆炸演示视频/)

# URDF 与 Isaac Lab 闭环 USD 模型说明

本目录仅保留仿真与强化学习训练真正使用的精简资产（已清除全部过程调试快照，瘦身 40+ MB）：

```text
02_URDF与USD模型/
├── URDF/                                         # 标准 URDF（适用于 ROS / MuJoCo / 网页查看器）
│   ├── robot.urdf                                # 完整 19 连杆 / 18 树关节 URDF（含 4 组 1:1 反向齿轮 mimic）
│   └── meshes/                                   # visual/ 与 collision/ 全部 STL 网格（222 个）
├── USD_IsaacLab/                                 # Isaac Lab 实机强化学习训练用最终闭环 USD（仅 3 个文件）
│   ├── robot_wlr_closed_loop.usd                 # 单文件自包含双侧闭环基础模型（10.2 MB，含闭环约束、齿轮联动与自碰撞）
│   ├── robot_wlr_stationary_wheel_colliders.usda # 覆写层 1：将轮毂碰撞替换为平滑圆柱体（1.6 KB）
│   └── robot_wlr_range_checked.usda              # 覆写层 2：加入实测无碰撞关节限位（1.3 KB，Isaac Lab 推荐入口）
└── README.md                                     # 本说明文件
```

---

## 一、Isaac Lab USD 分层使用说明（`USD_IsaacLab/`）

三层通过相对路径 `subLayers` 自动叠加，**直接加载入口文件即可**：

1. **`robot_wlr_range_checked.usda`（推荐直接作为强化学习训练入口）**
   - 自动引用 `./robot_wlr_stationary_wheel_colliders.usda` → `./robot_wlr_closed_loop.usd`；
   - 已包含 1° 步进运动学/自碰撞审计后的安全髋关节角度限位（`link1/3/10/12_joint`: `[-15°, +35°]`；`link2/4/11/13_joint`: `[-25°, +20°]`）。
2. **`robot_wlr_stationary_wheel_colliders.usda`**
   - 保留全部视觉网格、质量惯量与闭环约束，仅将左右轮毂（`link9`、`link18`）的三角面碰撞替换为精确圆柱体（`R = 40.0 mm`、`W = 30.0 mm`），显著提升平地与台阶接触稳定性。
3. **`robot_wlr_closed_loop.usd`**
   - 完整自包含二进制 USD（`PXR-USDC`），无任何外部贴图或子层依赖，可直接单独拖入 Isaac Sim 打开预览。

---

## 二、URDF 拓扑结构与闭环说明（`URDF/robot.urdf`）

### 1. 连杆与关节分组（19 连杆 / 18 树关节）

- **机身基座（1 个 `base_link`）**：固定机架、上下前后盖板、电池仓及 4 台 DM-J4310 电机定子壳体。
- **每侧 9 个活动连杆与树关节**（前缀 `right_` / `left_`）：

| 父连杆 | 子连杆 | 轴心代号 | 性质 |
| :--- | :--- | :---: | :--- |
| `base_link` | `motor_a_input` | `RA` | DM-J4310 A 主动输入 |
| `base_link` | `motor_b_input` | `RB` | DM-J4310 B 主动输入 |
| `base_link` | `hip_a_crank` | `O` | 内侧 27:27 齿轮反向 1:1 耦合输出（短曲柄） |
| `base_link` | `upper_leg` | `O` | 外侧 27:27 齿轮反向 1:1 耦合输出（大腿主连杆） |
| `upper_leg` | `rocker` | `Q` | 摇杆被动转动 |
| `hip_a_crank` | `coupler_29` | `S` | 短连杆 C 被动转动 |
| `upper_leg` | `lower_leg` | `K` | 小腿主膝被动转动 |
| `rocker` | `coupler_35` | `E` | 连杆 A 被动转动 |
| `lower_leg` | `wheel` | `W` | DM-H6215 主动轮毂转动 |

> 整机共 **6 个主动关节**（4 个髋电机 + 2 个轮毂电机），其余为齿轮耦合或闭链被动关节。

### 2. 双侧闭环切口说明

标准 URDF 仅支持树状拓扑，因此在以下 **4 处闭环切口**断开（几何与质量完整保留，未删除任何杆件）：

| 闭环切口代号 | 需在仿真器中补回约束的两个连杆 |
| :---: | :--- |
| **`C`**（左右各 1） | `coupler_29`（短连杆 C）↔ `rocker`（摇杆） |
| **`D`**（左右各 1） | `coupler_35`（连杆 A）↔ `lower_leg`（小腿） |

- 在 **Isaac Sim / Isaac Lab** 中请直接使用 `USD_IsaacLab/robot_wlr_range_checked.usda`（上述 4 处闭环约束与 4 组齿轮联动均已配置完成）；
- 在 **MuJoCo** 或其他纯 URDF 仿真器中导入 `URDF/robot.urdf` 时，需在仿真器中为左右 `C`、`D` 补回闭环等式约束（如 MuJoCo `<equality><connect .../></equality>`）。

### 3. 姿态一致性核对

`URDF/robot.urdf` 及全部 `meshes/` 均在同一固定姿态下重新导出与对齐，左右轮胎网格中心到轮轴的径向偏差 `< 1.2e-6 mm`，可直接用于仿真导入与动力学参数标定。
