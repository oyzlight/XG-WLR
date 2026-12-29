<div align="center">

# 🦾 串联闭链轮腿机器人（Wheel_legged_RL）

**CNC 6061 铝机架 · 外置 27:27 双侧闭链六连杆 · Isaac Lab 强化学习 · STM32H723 实机部署**

<p>
  <img src="https://img.shields.io/badge/CAD-SolidWorks%202025-0078D4?style=flat-square" alt="SolidWorks 2025">
  <img src="https://img.shields.io/badge/STEP-44%20Parts-0EA5E9?style=flat-square" alt="44 STEP Parts">
  <img src="https://img.shields.io/badge/Sim-Isaac%20Lab%20%7C%20URDF%20%26%20USD-16A34A?style=flat-square" alt="Isaac Lab URDF & USD">
  <img src="https://img.shields.io/badge/MCU-STM32H723%20(DM--MC02)-EA580C?style=flat-square" alt="STM32H723 DM-MC02">
  <img src="https://img.shields.io/badge/Mass-4.2%20kg%20(6S%202200mAh)-7C3AED?style=flat-square" alt="4.2 kg">
  <img src="https://img.shields.io/badge/License-MIT-64748B?style=flat-square" alt="MIT License">
</p>

[🧭 快速索引](#nav) · [🖼️ 整机预览](#preview) · [🎬 爆炸演示](#videos) · [📂 文件树](#tree) · [⚙️ 核心参数](#specs) · [🙏 致谢](#ack)

</div>

---

自制串联闭链轮腿机器人开源仓库，按 **机械 / 硬件 / 软件** 三个模块逐步整理发布：

- **机械构型参考**：合肥工业大学苍穹竞技机器人队（HFUT Skywalker）开源桌面串联式轮腿调试平台（*《RM2026-桌面串联式轮腿调试平台开源》*），在此基础上改造成 **CNC 6061 铝合金机身 + 外置 27:27 齿轮传动双侧闭链六连杆 + FR4/G10 玻璃纤维双轴机内支撑套 + 前板 ABS 快拆压块 + 全套黑色 POM 台阶连杆轴套**；
- **强化学习部署参考**：复旦大学星云 EGA 战队平衡步兵强化学习训练与部署思路（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)），基于 Isaac Lab 仿真训练并部署至 **STM32H723（DM-MC02）** 实机运行。

---

<a id="nav"></a>
## 🧭 快速索引目录

| 模块 | 核心资产 | 直达超链接 | 规格 / 状态 |
| :--- | :--- | :--- | :--- |
| **🔧 SolidWorks (SW)** | 最终优化版整机总装 | [总装 `Robot_WLR_Final.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) · [全部零件 `parts/`](01_机械_Mechanical/01_SolidWorks_最终优化版/parts/) | ✅ 37 实例 / 29 零件 · 48 配合全绿 |
| **🏭 发加工 STEP 包** | 全机纯单件无电机 STEP | [44 件图解加工清单](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) · [`STEP_加工零件包/`](01_机械_Mechanical/01_SolidWorks_最终优化版/STEP_加工零件包/) | ✅ 机身 16 + 轮腿 26 + 拼版 2 · 含 39 预览图 |
| **📐 URDF 模型** | 标准树状模型与网格 | [`robot.urdf`](01_机械_Mechanical/02_URDF与USD模型/URDF/robot.urdf) · [`URDF/` 目录](01_机械_Mechanical/02_URDF与USD模型/URDF/) · [闭环说明](01_机械_Mechanical/02_URDF与USD模型/README.md) | ✅ 19 连杆 / 18 树关节 · 222 STL |
| **🚀 Isaac Lab USD** | 实机训练用闭环 USD | [训练入口 `robot_wlr_range_checked.usda`](01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/robot_wlr_range_checked.usda) · [基础闭环 `.usd`](01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/robot_wlr_closed_loop.usd) | ✅ 精简 3 文件 · 含圆柱轮胎与安全限位 |
| **🎬 配图与演示视频** | 视图、轴套标注与爆炸动画 | [轴套位置标注图](01_机械_Mechanical/03_配图与爆炸演示视频/03_闭链六连杆黑色POM轴套位置标注.jpg) · [全部配图与视频](01_机械_Mechanical/03_配图与爆炸演示视频/) | ✅ 5 张高清图 + 2 组内嵌 GIF / 720p MP4 |
| **⚡ 硬件与引脚** | 物料清单与 STM32H723 引脚 | [硬件与引脚说明 `README.md`](02_硬件_Hardware/README.md) · [`02_硬件_Hardware/`](02_硬件_Hardware/) | ✅ 17 引脚总表 · 双 CAN 电机 ID · ELRS 通道 |
| **💻 软件与固件** | STM32 固件、RL 训练与上位机 | [软件总览 `README.md`](03_软件_Software/README.md) · [STM32 固件与 `.hex`](03_软件_Software/01_STM32H723实机固件/README.md) · [RL 环境与权重](03_软件_Software/02_RL训练环境与权重/README.md) · [PC 上位机](03_软件_Software/03_PC上位机调试工具/README.md) | ✅ 源码 + 成品 `.hex` + 黄金 ONNX/PT + 3 GUI |

---

<a id="preview"></a>
## 🖼️ 整机结构预览（最终优化版）

### 1. 机身俯视与前上等轴测特写

![整机俯视与等轴测特写](01_机械_Mechanical/03_配图与爆炸演示视频/01_整机俯视与等轴测特写.jpg)

### 2. 整机四视图

![整机四视图](01_机械_Mechanical/03_配图与爆炸演示视频/02_整机四视图.jpg)

<a id="videos"></a>
### 3. 3D 爆炸与安装演示视频（内嵌播放）

#### 全机全局爆炸演示（18 秒）

![整机全局爆炸演示](01_机械_Mechanical/03_配图与爆炸演示视频/整机全局爆炸演示.gif)

> 🎬 [查看 / 下载 1280×720 高清原视频：整机全局爆炸演示.mp4](01_机械_Mechanical/03_配图与爆炸演示视频/整机全局爆炸演示.mp4)

#### 侧板 × 绿色玻璃纤维双轴内支撑套 5 步安装演示（15 秒）

![侧板与玻纤套安装演示](01_机械_Mechanical/03_配图与爆炸演示视频/侧板与玻纤套安装演示.gif)

> 🎬 [查看 / 下载 1280×720 高清原视频：侧板与玻纤套安装演示.mp4](01_机械_Mechanical/03_配图与爆炸演示视频/侧板与玻纤套安装演示.mp4)

---

<a id="tree"></a>
## 📂 仓库目录结构

```text
Wheel_legged_RL/
├── 01_机械_Mechanical/                       # ✅ 已上传：最终优化版机械全套资料
│   ├── 01_SolidWorks_最终优化版/
│   │   ├── Robot_WLR_Final.SLDASM            # 唯一最终完整总装（37 实例 / 29 零件全收口至 parts/）
│   │   ├── parts/                            # 全部 29 个 SolidWorks 零件（.SLDPRT）及材料库
│   │   ├── STEP_加工零件包/                   # 44 个纯单件无电机 STEP（机身 16 + 轮腿 26 + 拼版 2 + 39 预览图）
│   │   └── README.md                         # 装配说明、图解加工清单与整机质量核对
│   ├── 02_URDF与USD模型/
│   │   ├── URDF/                             # robot.urdf + meshes/（222 个 visual/collision STL）
│   │   ├── USD_IsaacLab/                     # 最终 3 文件（基础闭环 USD + 圆柱轮胎层 + 限位训练入口层）
│   │   └── README.md                         # URDF/USD 拓扑、闭环切口与分层加载说明
│   └── 03_配图与爆炸演示视频/
│       ├── 01_整机俯视与等轴测特写.jpg
│       ├── 02_整机四视图.jpg
│       ├── 03_闭链六连杆黑色POM轴套位置标注.jpg
│       ├── 04_整机全局爆炸分镜.jpg
│       ├── 05_侧板与玻纤套5步安装分镜.jpg
│       ├── 整机全局爆炸演示.gif / .mp4
│       └── 侧板与玻纤套安装演示.gif / .mp4
├── 02_硬件_Hardware/                         # ✅ 已上传：核心硬件物料、STM32H723 引脚总表、双 CAN 电机与 ELRS 接线说明
│   └── README.md
└── 03_软件_Software/                         # ✅ 已上传：STM32H723 固件、Isaac Lab RL 训练/导出与 SWD 上位机
    ├── 01_STM32H723实机固件/                 # V8.4 实机控制与 Cube.AI 源码、.ioc、Keil 工程及成品 WLR_Code.hex/.axf
    ├── 02_RL训练环境与权重/                  # 自研闭链六连杆 Isaac Lab 任务、课程训练/导出脚本与黄金 ONNX/PT 权重
    ├── 03_PC上位机调试工具/                  # 零点标定 / 电机诊断 / 实时波形与 CSV 录波 3 款 Python SWD GUI
    └── README.md                             # 软件架构与 5 步实机上手指南
```

---

<a id="specs"></a>
## ⚙️ 整机核心参数与加工配件

| 项目 | 规格 / 参数 |
| :--- | :--- |
| **腿部构型** | 双侧对称闭链六连杆 + 外置 27:27 反向 1:1 齿轮传动（双髋同轴输入，无膝电机） |
| **髋关节电机（×4）** | **达妙 DM-J4310-2EC V1.1**（24 V，内置 10:1 减速，额定 `3 Nm` / 峰值 `7 Nm`，空载 `200 rpm`） |
| **轮毂电机（×2）** | **达妙 DM-H6215**（24 V，直驱 1:1，额定 `1 Nm` / 峰值 `2 Nm`，空载 `320 rpm`）+ 聚氨酯轮胎 |
| **主控板** | **达妙 DM-MC02（STM32H723VGT6）**，板载 BMI088 IMU，FDCAN 总线，ELRS/CRSF 遥控 |
| **供电电池** | **6S 2200 mAh** 航模锂电池，内置中置电池仓（兼容仓体空间 `135 × 43 × 42 mm`） |
| **核心结构件** | 6061 铝 CNC（上下后侧板与连杆）+ **FR4/G10 玻璃纤维**（双轴机内支撑套）+ 黑色 ABS（前面板与 4×前板压块） |
| **整机总质量** | 约 **`4.2 kg`**（含 6S 2200 mAh 电池，详见 [装配与加工清单](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md)） |
| **核心紧固件与五金** | 连杆关节：3 款黑色 POM 台阶轴套（单边 2 大 + 4 统一小轴套）+ **304 M4 不锈钢子母铆螺丝对接** + 两边各 1 片 **`304 M4×12×0.8` 垫片**；后板翻盖：**304 不锈钢小 1 寸合页 ×2**（`25×18.5×0.8 mm`，轴径 `Ø4`，孔径 `Ø3`，孔距 `17×11.5 mm`）+ 上板磁铁 `5×3.8×5.2 mm` ×2；G10 支撑套：`M3×12` 90° 沉头 ×6 + `M3×6` 顶丝 ×2；前板压块：`M3×10` 半圆头 + M3 防松螺母 ×4 |

> [!IMPORTANT]
> **装机与电机接线重要提醒（前髋矮齿 / 后髋高齿）**
> - **实机配置（按前进正方向）**：**前髋（`HIP_1` / `Input_A`）为矮齿轮**（内层 `12.5 mm` 主动齿 `Gear_Input_A_27T_T12p5.STEP`，驱动内侧从动轮 → 空心轴套 → 外端短曲柄）；**后髋（`HIP_2` / `Input_B`）为高齿轮**（外层 `21.4 mm` 光滑圆柱加长主动齿 `Gear_Input_B_Integral_27T_L21p4.STEP`，驱动外侧从动轮 → 大腿主连杆）。
> - **CAD 对照与代码兼容提示**：SolidWorks 总装 `Robot_WLR_Final.SLDASM` 中前后面板方向与实机互为镜像（CAD 中 `Input_A` 矮齿在 `-X` 侧、`Input_B` 高齿在 `+X` 侧）。如果复刻时直接按 CAD 装成了**「前高后矮」**也完全没关系，**不用拆机重装，只需在固件代码中对应调整电机映射与正方向（`motor_direction.c` / `policy_observation.c` 及 IMU 前向轴）即可正常部署**。

> 配套 MuJoCo LQR/VMC 控制仿真仓库：[oyzlight/mujoco-lqr-vmc-wheel-legged-robot](https://github.com/oyzlight/mujoco-lqr-vmc-wheel-legged-robot)

---

<a id="ack"></a>
## 🙏 致谢与参考（Acknowledgements）

1. **合肥工业大学 · 苍穹竞技机器人队（HFUT Skywalker）**：*《【RM2026-桌面串联式轮腿调试平台开源】合肥工业大学-苍穹战队》*（机械结构构型参考）
2. **复旦大学 · 星云 EGA 战队**：*《【RM2026 复旦大学星云EGA战队】平衡步兵强化学习控制训练/部署开源》*（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)，强化学习部署思路参考）
3. **Isaac Lab / `robot_lab`**、**MuJoCo**、**达妙科技（DM-MC02 / DM-J4310 / DM-H6215）**

---

## 📄 开源协议

本项目基于 [MIT License](LICENSE) 开源。
