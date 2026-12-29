# 串联闭链轮腿机器人（Wheel_legged_RL）

自制串联闭链轮腿机器人开源仓库，按 **机械 / 硬件 / 软件** 三个模块逐步整理发布。

- **机械构型参考**：合肥工业大学苍穹竞技机器人队（HFUT Skywalker）开源桌面串联式轮腿调试平台（*《RM2026-桌面串联式轮腿调试平台开源》*），在此基础上改造成 **CNC 6061 铝合金机身 + 外置 27:27 齿轮传动双侧闭链六连杆 + FR4/G10 玻璃纤维双轴机内支撑套 + 前板 ABS 快拆压块**；
- **强化学习部署参考**：复旦大学星云 EGA 战队平衡步兵强化学习训练与部署思路（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)），基于 Isaac Lab 仿真训练并部署至 **STM32H723（DM-MC02）** 实机运行。

---

## 快速索引目录

| 分类 | 直达超链接 |
| :--- | :--- |
| **SolidWorks (SW)** | [SW 总目录](01_机械_Mechanical/01_SolidWorks_最终优化版/) · [零干涉整机总成 `.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_CNC_battery135_v2_Preview.SLDASM) · [可动联动总成 `.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_CNC_battery135_MOVABLE.SLDASM) · [发加工 STEP 包](01_机械_Mechanical/01_SolidWorks_最终优化版/updated_20261228/) · [零件库 `parts/`](01_机械_Mechanical/01_SolidWorks_最终优化版/parts/) |
| **URDF 模型** | [`robot.urdf`](01_机械_Mechanical/02_URDF与USD模型/WLR_URDF/robot.urdf) · [URDF 完整归档 `.zip`](01_机械_Mechanical/02_URDF与USD模型/Robot_CNC_battery135_MOVABLE_corrected_tree_URDF.zip) · [URDF 分组说明](01_机械_Mechanical/02_URDF与USD模型/URDF分组说明.md) |
| **USD 模型 (Isaac Lab)** | [双侧闭环 `robot_both_legs_closed.usd`](01_机械_Mechanical/02_URDF与USD模型/WLR_URDF/robot_both_legs_closed.usd) · [基础 `robot.usd`](01_机械_Mechanical/02_URDF与USD模型/WLR_URDF/robot.usd) · [全部 USD 与 Mesh 目录](01_机械_Mechanical/02_URDF与USD模型/WLR_URDF/) · [闭环联动说明](01_机械_Mechanical/02_URDF与USD模型/统一姿态与闭环联动说明.md) |
| **机械配图与视频** | [结构图片与演示视频目录](01_机械_Mechanical/03_配图与爆炸演示视频/) · [整机质量核对报告](01_机械_Mechanical/01_SolidWorks_最终优化版/质量核对报告.md) |
| **模块与章节跳转** | [整机结构预览](#整机结构预览最终优化版) · [3D 爆炸与安装演示视频](#3-3d-爆炸与安装演示视频内嵌播放) · [仓库目录结构](#仓库目录结构) · [整机核心参数](#整机核心参数与加工配件) · [硬件目录（待上传）](02_硬件_Hardware/) · [软件目录（待上传）](03_软件_Software/) · [致谢与参考](#致谢与参考acknowledgements) |

---

## 整机结构预览（最终优化版）

### 1. 机身俯视与前上等轴测特写

![整机俯视与等轴测特写](01_机械_Mechanical/03_配图与爆炸演示视频/01_整机俯视与等轴测特写.jpg)

### 2. 整机四视图

![整机四视图](01_机械_Mechanical/03_配图与爆炸演示视频/02_整机四视图.jpg)

### 3. 3D 爆炸与安装演示视频（内嵌播放）

#### 全机 31 组件全局爆炸演示（18 秒）

![整机全局爆炸演示](01_机械_Mechanical/03_配图与爆炸演示视频/整机全局爆炸演示.gif)

> 🎬 [查看 / 下载 1280×720 高清原视频：整机全局爆炸演示.mp4](01_机械_Mechanical/03_配图与爆炸演示视频/整机全局爆炸演示.mp4)

#### 侧板 × 绿色玻璃纤维双轴内支撑套 5 步安装演示（15 秒）

![侧板与玻纤套安装演示](01_机械_Mechanical/03_配图与爆炸演示视频/侧板与玻纤套安装演示.gif)

> 🎬 [查看 / 下载 1280×720 高清原视频：侧板与玻纤套安装演示.mp4](01_机械_Mechanical/03_配图与爆炸演示视频/侧板与玻纤套安装演示.mp4)

---

## 仓库目录结构

| 目录 | 状态 | 说明 |
| :--- | :---: | :--- |
| [`01_机械_Mechanical/`](01_机械_Mechanical/) | ✅ 已上传 | 最终优化版 SolidWorks 完整装配体与发加工 STEP 包、URDF 与 Isaac Lab 闭环 USD 模型、结构配图与 3D 爆炸/安装演示视频 |
| [`02_硬件_Hardware/`](02_硬件_Hardware/) | 🚧 待上传 | 主控开发板（DM-MC02 STM32H723）、达妙电机手册、前面板屏幕与电源板资料（后续更新） |
| [`03_软件_Software/`](03_软件_Software/) | 🚧 待上传 | STM32H723 实机强化学习部署固件、PC 上位机调试工具与强化学习权重（后续更新） |

### 机械部分文件索引（`01_机械_Mechanical/`）

```text
01_机械_Mechanical/
├── 01_SolidWorks_最终优化版/         # 最终优化完整可动 SolidWorks 装配体 + 可直接发加工的 STEP 包
│   ├── Robot_CNC_battery135_v2_Preview.SLDASM  # 含玻纤套 + 4×ABS 压块的零干涉整机总成
│   ├── Robot_CNC_battery135_MOVABLE.SLDASM     # 带 ANGLE_CONTROL 机构联动配合的可动总成
│   ├── parts/                                  # 全套 SolidWorks 零件
│   ├── updated_20261228/                       # 加工成品 STEP/SLDPRT（G10 玻纤套、ABS 压块单件/4件版、T型槽上板、下板、沉头侧板）
│   ├── README.md                               # 装配体联动操作说明
│   ├── 质量核对报告.md                          # 整机约 3.82 kg 分项质量核对
│   ├── 各部件质量明细.csv
│   └── 全部实体质量明细.csv
├── 02_URDF与USD模型/                # 用于 Isaac Lab / MuJoCo 训练的完整 URDF 与闭环 USD 资产
│   ├── WLR_URDF/                   # robot.urdf / robot.usd / 闭环 USD / configuration/ / meshes/
│   ├── Robot_CNC_battery135_MOVABLE_corrected_tree_URDF.zip
│   ├── URDF分组说明.md
│   └── 统一姿态与闭环联动说明.md
└── 03_配图与爆炸演示视频/
    ├── 01_整机俯视与等轴测特写.jpg
    ├── 02_整机四视图.jpg
    ├── 04_整机全局爆炸分镜.jpg
    ├── 05_侧板与玻纤套5步安装分镜.jpg
    ├── 整机全局爆炸演示.gif
    ├── 整机全局爆炸演示.mp4
    ├── 侧板与玻纤套安装演示.gif
    └── 侧板与玻纤套安装演示.mp4
```

---

## 整机核心参数与加工配件

| 项目 | 规格 / 参数 |
| :--- | :--- |
| **腿部构型** | 双侧对称闭链六连杆 + 外置 27:27 反向 1:1 齿轮传动（双髋同轴输入，无膝电机） |
| **髋关节电机（×4）** | **达妙 DM-J4310-2EC V1.1**（24 V，内置 10:1 减速，额定 `3 Nm` / 峰值 `7 Nm`，空载 `200 rpm`） |
| **轮毂电机（×2）** | **达妙 DM-H6215**（24 V，直驱 1:1，额定 `1 Nm` / 峰值 `2 Nm`，空载 `320 rpm`）+ 聚氨酯轮胎 |
| **主控板** | **达妙 DM-MC02（STM32H723VGT6）**，板载 BMI088 IMU，FDCAN 总线，ELRS/CRSF 遥控 |
| **供电电池** | **6S 3500 mAh**（`135 × 43 × 42 mm`，约 `350 g`），内置中置电池仓 |
| **核心结构件** | 6061 铝 CNC（上下后侧板与连杆）+ **FR4/G10 玻璃纤维**（双轴机内支撑套）+ 黑色 ABS（前面板与 4×前板压块） |
| **整机质量** | 约 **`3.82 kg`**（详见 [质量核对报告.md](01_机械_Mechanical/01_SolidWorks_最终优化版/质量核对报告.md)） |
| **新增件配用螺丝** | 双轴 G10 支撑套：`M3×12` 90° 沉头内六角 ×6 + `M3×6` 机米顶丝 ×2；前板 ABS 压块：`M3×10` 半圆头内六角 + M3 防松螺母 ×4 |

> 配套 MuJoCo LQR/VMC 控制仿真仓库：[oyzlight/mujoco-lqr-vmc-wheel-legged-robot](https://github.com/oyzlight/mujoco-lqr-vmc-wheel-legged-robot)

---

## 致谢与参考（Acknowledgements）

1. **合肥工业大学 · 苍穹竞技机器人队（HFUT Skywalker）**：*《【RM2026-桌面串联式轮腿调试平台开源】合肥工业大学-苍穹战队》*（机械结构构型参考）
2. **复旦大学 · 星云 EGA 战队**：*《【RM2026 复旦大学星云EGA战队】平衡步兵强化学习控制训练/部署开源》*（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)，强化学习部署思路参考）
3. **Isaac Lab / `robot_lab`**、**MuJoCo**、**达妙科技（DM-MC02 / DM-J4310 / DM-H6215）**

---

## 开源协议

本项目基于 [MIT License](LICENSE) 开源。
