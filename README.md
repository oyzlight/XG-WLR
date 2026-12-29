<div align="center">

# 🦾 串联闭链轮腿机器人（Wheel_legged_RL）

**CNC 6061 铝机架 · 外置 27:27 双侧闭链六连杆 · Isaac Lab 强化学习 · STM32H723 实机部署**

<p>
  <a href="https://www.bilibili.com/video/BV1VfSuztE96/">
    <img src="https://img.shields.io/badge/Bilibili-Sim2Real%20Demo-FB7299?style=flat-square&logo=bilibili&logoColor=white" alt="Bilibili Sim2Real Demo">
  </a>
  <img src="https://img.shields.io/badge/CAD-SolidWorks%202025-0078D4?style=flat-square" alt="SolidWorks 2025">
  <img src="https://img.shields.io/badge/STEP-44%20Parts-0EA5E9?style=flat-square" alt="44 STEP Parts">
  <img src="https://img.shields.io/badge/Sim-Isaac%20Lab%20%7C%20URDF%20%26%20USD-16A34A?style=flat-square" alt="Isaac Lab URDF & USD">
  <img src="https://img.shields.io/badge/MCU-STM32H723%20(DM--MC02)-EA580C?style=flat-square" alt="STM32H723 DM-MC02">
  <img src="https://img.shields.io/badge/Mass-4.2%20kg%20(6S%202200mAh)-7C3AED?style=flat-square" alt="4.2 kg">
  <img src="https://img.shields.io/badge/License-MIT-64748B?style=flat-square" alt="MIT License">
</p>

[🎬 Sim2Real 演示](#demo) · [🧭 快速索引](#nav) · [🖼️ 结构与爆炸](#structure) · [🚀 复刻路线](#quickstart) · [📂 目录树](#tree) · [⚙️ 核心参数](#specs) · [🙏 致谢](#ack)

</div>

---

自制串联闭链轮腿机器人**全栈开源仓库**，涵盖 **机械结构（SolidWorks / STEP / URDF / Isaac Lab USD）· 硬件与引脚分配（DM-MC02 STM32H723）· 软件算法（Isaac Lab RL 训练 / 黄金权重 / 500 Hz 实机固件 / SWD 上位机）** 三大完整模块：

- **机械构型参考**：合肥工业大学苍穹竞技机器人队（HFUT Skywalker）开源桌面串联式轮腿调试平台（*《RM2026-桌面串联式轮腿调试平台开源》*），在此基础上升级为 **CNC 6061 铝合金机身 + 外置 27:27 齿轮传动双侧闭链六连杆 + FR4/G10 玻璃纤维双轴机内支撑套 + 前板 ABS 快拆压块 + 全套黑色 POM 台阶连杆轴套 + 4×外置防撞滚轮**；
- **强化学习部署参考**：复旦大学星云 EGA 战队平衡步兵强化学习训练与部署思路（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)），基于 **Isaac Lab** 多模式课程强化学习训练，单主控 **STM32H723（DM-MC02）** 本地运行 `500 Hz` 闭环控制与 `100 Hz` 神经网络策略推理，实现 **平地平衡、变速转向、无级调腿高、倒地自起立、动态侧身、交叉步、原地跳跃与上下台阶**。

---

<a id="demo"></a>
## 🎬 仿真与实机 Sim2Real 演示

> [!TIP]
> 📺 **完整高清实机 Sim2Real 演示视频（Bilibili）**：[**串联腿 Sim2Real — 点击前往 B 站观看高清原片（BV1VfSuztE96）**](https://www.bilibili.com/video/BV1VfSuztE96/)

### 1. 实机部署演示（STM32H723 · 500 Hz 闭环 + 100 Hz 策略推理）

| 实机助跑跳上台阶并稳站 | 实机原地爆发跳跃 |
| :---: | :---: |
| <img src="docs/media/real_stair_up.gif" width="430" alt="实机跳上台阶"> | <img src="docs/media/real_jump.gif" width="430" alt="实机原地跳跃"> |
| **实机下台阶落地稳姿** | **实机倒地一键自起立（RECOVER）** |
| <img src="docs/media/real_stair_drop.gif" width="430" alt="实机下台阶"> | <img src="docs/media/real_recover.gif" width="430" alt="实机倒地起立"> |
| **实机原地高速自旋平衡** | **实机动态侧身平衡** |
| <img src="docs/media/real_spin.gif" width="430" alt="实机高速自旋"> | <img src="docs/media/real_roll_balance.gif" width="430" alt="实机动态侧身"> |

### 2. Isaac Lab 强化学习仿真演示（多模式统一策略）

| 连续跳上 4 级台阶 | 原地垂直爆发跳跃 |
| :---: | :---: |
| <img src="docs/media/sim_stair_ascent.gif" width="430" alt="仿真连续上台阶"> | <img src="docs/media/sim_jump.gif" width="430" alt="仿真原地跳跃"> |
| **连续下 9 级楼梯** | **180° 完全倒置自恢复** |
| <img src="docs/media/sim_stair_descent.gif" width="430" alt="仿真连续下楼梯"> | <img src="docs/media/sim_recover_180.gif" width="430" alt="仿真180度倒置自恢复"> |
| **原地高速旋转** | **高速飞坡空中稳姿落地** |
| <img src="docs/media/sim_spin.gif" width="430" alt="仿真高速旋转"> | <img src="docs/media/sim_ramp_fly.gif" width="430" alt="仿真高速飞坡"> |

---

<a id="nav"></a>
## 🧭 快速索引目录

| 分类 | 核心模块 | 直达超链接 | 交付状态 |
| :--- | :--- | :--- | :--- |
| **🔧 机械总览** | 机械结构与模型总入口 | [**`01_机械_Mechanical/`**](01_机械_Mechanical/README.md) | ✅ 全套优化版已开源 |
| **🔩 SolidWorks** | 最终优化版整机总装 | [总装 `Robot_WLR_Final.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) · [全部零件 `parts/`](01_机械_Mechanical/01_SolidWorks_最终优化版/parts/) | ✅ 37 实例 / 29 零件 · 48 配合全绿 |
| **🏭 加工 STEP** | 全机纯单件无电机 STEP | [44 件图解加工清单](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) · [`STEP_加工零件包/`](01_机械_Mechanical/01_SolidWorks_最终优化版/STEP_加工零件包/) | ✅ 机身 16 + 轮腿 26 + 拼版 2 · 39 预览图 |
| **📐 URDF & USD** | 标准网格与 Isaac Lab 闭环资产 | [`robot.urdf`](01_机械_Mechanical/02_URDF与USD模型/URDF/robot.urdf) · [训练入口 `.usda`](01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/robot_wlr_range_checked.usda) · [闭环说明](01_机械_Mechanical/02_URDF与USD模型/README.md) | ✅ 222 STL + 精简 3 文件闭环 USD |
| **⚡ 硬件与引脚** | BOM、17 引脚总表与接线拓扑 | [**硬件与引脚说明 `README.md`**](02_硬件_Hardware/README.md) | ✅ DM-MC02 丝印对照 · 双 CAN ID · ELRS |
| **⚙️ STM32 固件** | 实机 V8.4 源码与免编译 `.hex` | [固件说明 `README.md`](03_软件_Software/01_STM32H723实机固件/README.md) · [成品 `WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) | ✅ 500 Hz 闭环 + 100 Hz Cube.AI + 3 专职头 |
| **🧠 RL 训练** | Isaac Lab 闭链任务与黄金权重 | [RL 说明 `README.md`](03_软件_Software/02_RL训练环境与权重/README.md) · [黄金 `.onnx`](03_软件_Software/02_RL训练环境与权重/weights/wlr_four_mode_policy_GOLDEN_StageD8.onnx) | ✅ 18 文件闭链任务 + 导出脚本 + 黄金权重 |
| **🖥️ PC 上位机** | SWD 非侵入式标定 / 诊断 / 波形 | [上位机说明 `README.md`](03_软件_Software/03_PC上位机调试工具/README.md) · [零点标定 GUI](03_软件_Software/03_PC上位机调试工具/wlr_zero_calib_gui.py) | ✅ 3 款轻量 Python GUI（零串口飞线） |

---

<a id="structure"></a>
## 🖼️ 整机结构预览与 3D 爆炸演示

### 1. 最终优化版整机视图

| 机身俯视与前上等轴测特写 | 整机四视图 |
| :---: | :---: |
| <img src="01_机械_Mechanical/03_配图与爆炸演示视频/01_整机俯视与等轴测特写.jpg" width="440" alt="整机俯视与等轴测特写"> | <img src="01_机械_Mechanical/03_配图与爆炸演示视频/02_整机四视图.jpg" width="440" alt="整机四视图"> |

### 2. 3D 爆炸与关键装配演示（内嵌播放）

| 全机全局爆炸演示（18 秒） | 侧板 × 绿色玻璃纤维双轴内支撑套 5 步安装演示（15 秒） |
| :---: | :---: |
| <img src="01_机械_Mechanical/03_配图与爆炸演示视频/整机全局爆炸演示.gif" width="440" alt="整机全局爆炸演示"> | <img src="01_机械_Mechanical/03_配图与爆炸演示视频/侧板与玻纤套安装演示.gif" width="440" alt="侧板与玻纤套安装演示"> |
| 🎬 [下载 720p 原视频：整机全局爆炸演示.mp4](01_机械_Mechanical/03_配图与爆炸演示视频/整机全局爆炸演示.mp4) | 🎬 [下载 720p 原视频：侧板与玻纤套安装演示.mp4](01_机械_Mechanical/03_配图与爆炸演示视频/侧板与玻纤套安装演示.mp4) |

> 查看闭链六连杆全部 6 处黑色 POM 轴套位置标注图与更多高清分镜：[`01_机械_Mechanical/03_配图与爆炸演示视频/`](01_机械_Mechanical/03_配图与爆炸演示视频/)

---

<a id="quickstart"></a>
## 🚀 4 步全栈复刻路线图

| 步骤 | 做什么 | 参考入口 |
| :---: | :--- | :--- |
| **Step 1 · 机械加工与装配** | 用 `STEP_加工零件包/`（44 件纯单件无电机）发 CNC / 车削 / ABS 加工，按总装 `Robot_WLR_Final.SLDASM` 与轴套标注图装配整机 | [44 件图解加工清单](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) |
| **Step 2 · 硬件接线与设 ID** | 准备 DM-MC02 + 4×`DM-J4310` + 2×`DM-H6215` + ELRS 接收机 + 6S 电池；6 台电机统一设为 `MIT + 1 Mbps` 与对应 `ESC_ID / MST_ID` | [硬件与 17 引脚总表](02_硬件_Hardware/README.md) |
| **Step 3 · 烧录固件与标定** | 通过 DAPLink 直接烧录 `WLR_Code.hex`，运行 `wlr_motor_diag_gui.py` 与 `wlr_zero_calib_gui.py` 完成在线自检与四髋一键零点保存 | [固件说明](03_软件_Software/01_STM32H723实机固件/README.md) · [PC 上位机](03_软件_Software/03_PC上位机调试工具/README.md) |
| **Step 4 · 仿真微调与二次训练** | 如需自定义技能或适配改款结构，将闭链 USD 与 `closed_chain_balance/` 接入 `robot_lab v2.3.2` 重训并一键导出 ONNX / C99 | [RL 训练与导出指南](03_软件_Software/02_RL训练环境与权重/README.md) |

---

<a id="tree"></a>
## 📂 仓库目录结构

```text
Wheel_legged_RL/
├── 01_机械_Mechanical/                       # ✅ 最终优化版机械全套资料
│   ├── 01_SolidWorks_最终优化版/             # Robot_WLR_Final.SLDASM + parts/ + 44 件纯加工 STEP 包与预览图
│   ├── 02_URDF与USD模型/                     # robot.urdf (222 STL) + Isaac Lab 精简 3 文件闭环 USD
│   ├── 03_配图与爆炸演示视频/                # 整机四视图、POM 轴套标注图、全局爆炸与玻纤套安装 GIF/MP4
│   └── README.md                             # 机械模块总览
├── 02_硬件_Hardware/                         # ✅ 核心硬件物料、STM32H723 17 引脚总表、双 CAN 电机 ID 与 ELRS 通道
│   └── README.md
├── 03_软件_Software/                         # ✅ STM32H723 实机固件、Isaac Lab RL 训练/权重与 SWD 上位机
│   ├── 01_STM32H723实机固件/                 # V8.4 源码、.ioc、Keil 工程及成品 WLR_Code.hex / .axf
│   ├── 02_RL训练环境与权重/                  # 自研闭链六连杆 Isaac Lab 任务、训练/导出脚本与黄金 ONNX 权重
│   ├── 03_PC上位机调试工具/                  # 零点标定 / 电机诊断 / 实时波形与 CSV 录波 3 款 Python SWD GUI
│   └── README.md                             # 软件架构与 5 步实机上手指南
├── docs/media/                               # 主页仿真与实机 Sim2Real 演示 GIF
└── README.md                                 # 本主页文档
```

---

<a id="specs"></a>
## ⚙️ 整机核心参数与装配提醒

| 项目 | 规格 / 参数 |
| :--- | :--- |
| **腿部构型** | 双侧对称闭链六连杆 + 外置 27:27 反向 1:1 齿轮传动（双髋同轴输入，无膝电机） |
| **髋关节电机（×4）** | **达妙 DM-J4310-2EC V1.1**（24 V，内置 10:1 减速，额定 `3 Nm` / 峰值 `7 Nm`，空载 `200 rpm`，MIT 模式） |
| **轮毂电机（×2）** | **达妙 DM-H6215**（24 V，直驱 1:1，额定 `1 Nm` / 峰值 `2 Nm`，空载 `320 rpm`，MIT 速度阻尼模式）+ `Ø80×30 mm` 聚氨酯轮胎 |
| **主控与传感** | **达妙 DM-MC02（STM32H723VGT6 @ 480 MHz）**，板载 BMI088 IMU（SPI2），双路 1 Mbps FDCAN，ELRS/CRSF 遥控（USART1 420k DMA） |
| **供电与总重** | **6S 2200 mAh** 航模锂电池（兼容仓体 `135 × 43 × 42 mm`），实机含电池总重约 **`4.2 kg`** |
| **核心结构件** | 6061 铝 CNC（上下后侧板与连杆）+ **FR4/G10 玻璃纤维**（双轴机内支撑套）+ 黑色 ABS（前面板与 4×前板压块）+ 白色 POM（4×外置防撞滚轮） |
| **核心紧固件与五金** | 连杆关节：3 款黑色 POM 台阶轴套（单边 2 大 + 4 统一小轴套）+ **304 M4 不锈钢子母铆螺丝对接** + 两侧各 1 片 **`304 M4×12×0.8` 垫片**；后板翻盖：**304 小 1 寸合页 ×2**（`25×18.5×0.8 mm`）+ 磁铁 `5×3.8×5.2 mm` ×2；G10 支撑套：`M3×12` 沉头 ×6 + `M3×6` 顶丝 ×2；前板压块：`M3×10` 半圆头 + 防松螺母 ×4 |

> [!IMPORTANT]
> **装机与电机接线重要提醒（前髋矮齿 / 后髋高齿）**
> - **实机配置（按前进正方向）**：**前髋（`HIP_1` / `Input_A`）为矮齿轮**（内层主动齿，驱动内侧从动轮 → 空心轴套 → 外端短曲柄）；**后髋（`HIP_2` / `Input_B`）为高齿轮**（外层 `21.4 mm` 光滑圆柱加长主动齿，驱动外侧从动轮 → 大腿主连杆）。
> - **CAD 对照与代码兼容提示**：SolidWorks 总装 `Robot_WLR_Final.SLDASM` 中前后面板方向与实机互为前后镜像。如果复刻时直接按 CAD 装成了**「前高后矮」**也完全没关系，**无需拆机改结构，只需在固件 `dm_motor.c` / `motor_direction.c` / `imu_frame.c` 中对应调整映射与方向符号即可正常部署**。

> 配套传统控制仿真仓库（MuJoCo LQR / VMC）：[oyzlight/mujoco-lqr-vmc-wheel-legged-robot](https://github.com/oyzlight/mujoco-lqr-vmc-wheel-legged-robot)

---

<a id="ack"></a>
## 🙏 致谢与参考（Acknowledgements）

1. **合肥工业大学 · 苍穹竞技机器人队（HFUT Skywalker）**：*《【RM2026-桌面串联式轮腿调试平台开源】合肥工业大学-苍穹战队》*（机械结构构型参考）
2. **复旦大学 · 星云 EGA 战队**：*《【RM2026 复旦大学星云EGA战队】平衡步兵强化学习控制训练/部署开源》*（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)，强化学习部署思路参考）
3. **Isaac Lab / `robot_lab`**、**MuJoCo**、**达妙科技（DM-MC02 / DM-J4310 / DM-H6215）**

---

## 📄 开源协议

本项目基于 [MIT License](LICENSE) 开源。
