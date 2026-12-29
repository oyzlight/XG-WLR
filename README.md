<div align="center">

<p align="right">
  <strong>简体中文</strong> · <a href="README_EN.md">English</a>
</p>

# 🦾 Wheel_legged_RL

### 全栈开源串联闭链轮腿机器人 · 从 CNC 结构到 STM32H723 强化学习实机部署

<p>
  <a href="https://www.bilibili.com/video/BV1VfSuztE96/">
    <img src="https://img.shields.io/badge/Bilibili-Sim2Real%20Demo-FB7299?style=for-the-badge&logo=bilibili&logoColor=white" alt="Bilibili Sim2Real Demo">
  </a>
  <a href="https://github.com/oyzlight/Wheel_legged_RL/stargazers">
    <img src="https://img.shields.io/github/stars/oyzlight/Wheel_legged_RL?style=for-the-badge&color=F59E0B" alt="GitHub Stars">
  </a>
  <a href="LICENSE">
    <img src="https://img.shields.io/badge/License-MIT-64748B?style=for-the-badge" alt="MIT License">
  </a>
</p>

<p>
  <img src="https://img.shields.io/badge/CAD-SolidWorks%202025%20%7C%2044%20STEPs-0078D4?style=flat-square" alt="SolidWorks 2025">
  <img src="https://img.shields.io/badge/Sim-Isaac%20Lab%20%7C%20URDF%20%26%20USD-16A34A?style=flat-square" alt="Isaac Lab">
  <img src="https://img.shields.io/badge/MCU-STM32H723%20(DM--MC02)-EA580C?style=flat-square" alt="STM32H723">
  <img src="https://img.shields.io/badge/Control-500Hz%20Loop%20%2B%20100Hz%20RL-0EA5E9?style=flat-square" alt="500Hz Loop">
  <img src="https://img.shields.io/badge/Mass-4.2%20kg%20(6S%202200mAh)-7C3AED?style=flat-square" alt="4.2 kg">
</p>

<img src="docs/media/hero_banner.jpg" width="100%" alt="Wheel_legged_RL Hero Banner">

<br/>

[✨ 核心亮点](#highlights) · [🎬 Sim2Real 演示](#demo) · [🧠 系统架构](#arch) · [🧭 快速索引](#nav) · [🚀 复刻指南](#quickstart) · [🖼️ 结构与爆炸](#structure) · [⚙️ 参数](#specs) · [❓ FAQ](#faq) · [🙏 致谢](#ack)

</div>

---

<a id="highlights"></a>
## ✨ 项目简介与核心亮点

**`Wheel_legged_RL`** 是一个完全开源的**串联闭链六连杆轮腿机器人全栈项目**，覆盖 **机械加工（SolidWorks / 44 件纯单件 STEP / URDF / Isaac Lab 闭环 USD）→ 硬件接线（单板 DM-MC02 STM32H723）→ 算法与部署（Isaac Lab 多模式课程 RL / 黄金权重 / 500 Hz 实机固件 / SWD 上位机）** 的完整闭环。

- **机械构型参考**：合肥工业大学苍穹竞技机器人队（HFUT Skywalker）开源桌面串联式轮腿调试平台（*《RM2026-桌面串联式轮腿调试平台开源》*）；
- **强化学习部署参考**：复旦大学星云 EGA 战队平衡步兵强化学习训练与部署思路（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)）。

| 维度 | 核心亮点 |
| :--- | :--- |
| **🔧 机械结构** | **6061 铝 CNC 机架 + 外置 27:27 同轴闭链六连杆**（无膝电机、低腿部惯量），新增 **G10 玻纤双轴机内支撑套**、前板 ABS 快拆压块、后板磁吸合页、12 处实机还原黑色 POM 台阶轴套与 4× 外置防撞滚轮；总重 **`4.2 kg`**（含 6S 电池） |
| **⚡ 极简硬件** | **单板达妙 DM-MC02（STM32H723VGT6）直驱全机 6 电机**，无需自制主控扩展板；仅占用 **17 个 MCU 引脚**（双路 1 Mbps FDCAN + 板载 SPI2 BMI088 + USART1 420k ELRS DMA + 3 路可控电源输出） |
| **🧠 端侧强化学习** | **Isaac Lab 多模式课程训练 + STM32Cube.AI FP32 端侧推理**，单步推理 `< 0.5 ms`，无跨任务延迟内联于 `500 Hz` 主闭环；支持 **平地平衡、无级调腿高、倒地自起立、侧身/交叉步、原地跳跃与跳上/下台阶** |
| **🛠️ 开箱即用复刻** | 提供 **44 个已去电机的纯单件 STEP**、**精简 3 文件闭环 USD**、**免装 Keil 直刷 `.hex` 固件** 以及 **3 款 SWD 非侵入式 Python GUI 工具**（四髋一键标定 / 电机诊断 / 实时波形与 CSV 录波） |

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

<a id="arch"></a>
## 🧠 全栈 Sim2Real 系统架构

```mermaid
flowchart LR
    subgraph MECH["01 · 机械与仿真资产"]
        SW["SolidWorks 2025<br/>44 件纯单件 STEP"] --> USD["URDF & Isaac Lab<br/>闭环六连杆 USD"]
    end

    subgraph TRAIN["02 · Isaac Lab 强化学习"]
        USD --> RL["四模式门控课程 PPO<br/>186 维观测 · 闭链 FK"]
        RL --> EXP["导出 FP32 ONNX<br/>+ C99 专职技能头"]
    end

    subgraph REAL["03 · STM32H723 实机部署 (DM-MC02)"]
        EXP --> MCU["500 Hz 主闭环 + 100 Hz 内联推理<br/>BMI088 SPI2 · ELRS 420k DMA"]
        MCU --> MOT["双路 1 Mbps FDCAN MIT<br/>4×DM-J4310 + 2×DM-H6215"]
        MCU -.->|"非侵入式 SWD"| GUI["PC 端 3 款 Python GUI<br/>零点标定 · 诊断 · 波形录波"]
    end
```

---

<a id="nav"></a>
## 🧭 快速索引目录

| 分类 | 核心资产 | 直达超链接 | 规格 / 状态 |
| :--- | :--- | :--- | :--- |
| **🔧 机械总览** | 机械结构与仿真资产入口 | [**`01_机械_Mechanical/`**](01_机械_Mechanical/README.md) | ✅ 最终优化版全套开源 |
| **🔩 SolidWorks** | 整机总装与统一零件库 | [`Robot_WLR_Final.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) · [`parts/`](01_机械_Mechanical/01_SolidWorks_最终优化版/parts/) | ✅ 37 实例 / 29 零件 · 48 配合全绿 |
| **🏭 发加工 STEP** | 全机纯单件无电机 STEP | [44 件图解加工清单](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) · [`STEP_加工零件包/`](01_机械_Mechanical/01_SolidWorks_最终优化版/STEP_加工零件包/) | ✅ 机身 16 + 轮腿 26 + 拼版 2 · 39 预览图 |
| **📐 URDF & USD** | 网格与 Isaac Lab 闭环模型 | [`robot.urdf`](01_机械_Mechanical/02_URDF与USD模型/URDF/robot.urdf) · [训练入口 `.usda`](01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/robot_wlr_range_checked.usda) · [说明](01_机械_Mechanical/02_URDF与USD模型/README.md) | ✅ 222 STL + 精简 3 文件闭环 USD |
| **⚡ 硬件与引脚** | BOM、17 引脚总表与接线图 | [**硬件与引脚说明 `README.md`**](02_硬件_Hardware/README.md) | ✅ DM-MC02 丝印对照 · 双 CAN ID · ELRS |
| **⚙️ STM32 固件** | V8.4 实机源码与直刷 `.hex` | [固件说明 `README.md`](03_软件_Software/01_STM32H723实机固件/README.md) · [成品 `WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) | ✅ 500 Hz 闭环 + Cube.AI + 3 专职头 |
| **🧠 RL 训练** | 闭链任务、脚本与黄金权重 | [RL 说明 `README.md`](03_软件_Software/02_RL训练环境与权重/README.md) · [黄金 `.onnx`](03_软件_Software/02_RL训练环境与权重/weights/wlr_four_mode_policy_GOLDEN_StageD8.onnx) | ✅ 18 文件任务包 + 导出脚本 + 黄金权重 |
| **🖥️ PC 上位机** | SWD 标定 / 诊断 / 实时波形 | [上位机说明 `README.md`](03_软件_Software/03_PC上位机调试工具/README.md) · [`wlr_zero_calib_gui.py`](03_软件_Software/03_PC上位机调试工具/wlr_zero_calib_gui.py) | ✅ 3 款轻量 Python GUI（零串口飞线） |

---

<a id="quickstart"></a>
## 🚀 4 步全栈复刻指南

| 步骤 | 核心操作 | 详细文档 |
| :---: | :--- | :--- |
| **1. 机械加工与装配** | 使用 `STEP_加工零件包/`（44 个纯单件无电机 STEP）发 CNC / 车削 / ABS 加工，对照 `Robot_WLR_Final.SLDASM` 与 6 处黑色 POM 轴套标注图完成整机装配 | [44 件图解加工清单](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) |
| **2. 硬件接线与设 ID** | 按 17 引脚总表连接双路 `XT30(2+2)` 电机菊花链与 `USART1` ELRS 接收机；用达妙调试助手将全部 6 台电机设为 **`MIT 模式 + 1 Mbps`** 与对应 `ESC_ID / MST_ID` | [硬件与 17 引脚总表](02_硬件_Hardware/README.md) |
| **3. 烧录固件与标定** | 用 DAPLink 直接烧录 `release/WLR_Code.hex`（免装 Keil），运行 `wlr_motor_diag_gui.py` 与 `wlr_zero_calib_gui.py` 完成在线自检与四髋一键零点保存 | [固件说明](03_软件_Software/01_STM32H723实机固件/README.md) · [PC 上位机](03_软件_Software/03_PC上位机调试工具/README.md) |
| **4. 仿真训练与微调** | 如需二次训练或适配改款结构，将闭链 USD 与 `closed_chain_balance/` 接入 `robot_lab v2.3.2` 重训并运行导出脚本一键生成 ONNX / C99 | [RL 训练与导出指南](03_软件_Software/02_RL训练环境与权重/README.md) |

<details>
<summary><b>📂 点击展开：仓库完整目录结构</b></summary>

```text
Wheel_legged_RL/
├── 01_机械_Mechanical/                       # ✅ 最终优化版机械全套资料
│   ├── 01_SolidWorks_最终优化版/             # Robot_WLR_Final.SLDASM + parts/ + 44 件纯加工 STEP 包与预览图
│   ├── 02_URDF与USD模型/                     # robot.urdf (222 STL) + Isaac Lab 精简 3 文件闭环 USD
│   ├── 03_配图与爆炸演示视频/                # 整机四视图、POM 轴套标注图、全局爆炸与玻纤套安装 GIF/MP4
│   └── README.md
├── 02_硬件_Hardware/                         # ✅ 核心硬件物料、STM32H723 17 引脚总表、双 CAN 电机 ID 与 ELRS 通道
│   └── README.md
├── 03_软件_Software/                         # ✅ STM32H723 实机固件、Isaac Lab RL 训练/权重与 SWD 上位机
│   ├── 01_STM32H723实机固件/                 # V8.4 源码、.ioc、Keil 工程及成品 WLR_Code.hex / .axf
│   ├── 02_RL训练环境与权重/                  # 自研闭链六连杆 Isaac Lab 任务、训练/导出脚本与黄金 ONNX 权重
│   ├── 03_PC上位机调试工具/                  # 零点标定 / 电机诊断 / 实时波形与 CSV 录波 3 款 Python SWD GUI
│   └── README.md
├── docs/media/                               # 主页 Hero Banner 与 12 组仿真/实机 Sim2Real 演示 GIF
├── README.md                                 # 中文主页文档
├── README_EN.md                              # English Documentation
└── LICENSE                                   # MIT License
```

</details>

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

> 更多高清渲染图与闭链六连杆全部 6 处黑色 POM 轴套位置标注见 [`01_机械_Mechanical/03_配图与爆炸演示视频/`](01_机械_Mechanical/03_配图与爆炸演示视频/)。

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
| **核心紧固件** | 连杆关节：3 款黑色 POM 台阶轴套（每侧 2 大 + 4 统一小轴套）+ **304 M4 不锈钢子母铆螺丝对接** + 两侧 **`304 M4×12×0.8` 垫片**；后板：**304 小 1 寸合页 ×2** + 磁铁 `5×3.8×5.2 mm` ×2；G10 支撑套：`M3×12` 沉头 ×6 + `M3×6` 顶丝 ×2；前板压块：`M3×10` 半圆头 + 防松螺母 ×4 |

> [!IMPORTANT]
> **装机与电机接线提醒（前髋矮齿 / 后髋高齿）**
> 实机前进方向上 **前髋（`HIP_1` / `Input_A`）为矮齿轮**，**后髋（`HIP_2` / `Input_B`）为高齿轮**；SolidWorks 总装 `Robot_WLR_Final.SLDASM` 前后面板方向与实机互为前后镜像。如果复刻时按 CAD 装成了**「前高后矮」**，**无需拆机改结构，只需修改固件 `dm_motor.c` / `motor_direction.c` / `imu_frame.c` 对应映射即可**。

> 配套传统控制仿真仓库（MuJoCo LQR / VMC）：[oyzlight/mujoco-lqr-vmc-wheel-legged-robot](https://github.com/oyzlight/mujoco-lqr-vmc-wheel-legged-robot)

---

<a id="faq"></a>
## ❓ 常见问题（FAQ）

<details>
<summary><b>1. 没有安装 Keil 或 STM32CubeMX，能直接复刻并调试吗？</b></summary>

可以。直接用 DAPLink / ST-Link 烧录 [`03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex)，再安装 `pyocd` 与 `pyelftools` 运行 3 款 Python SWD GUI 工具（自动加载配套 `WLR_Code.axf`），即可完成四髋零点标定、6 电机诊断与实时波形监控。

</details>

<details>
<summary><b>2. 为什么两颗 DM-H6215 轮毂电机也使用 MIT 模式，而不是达妙独立“速度模式”？</b></summary>

达妙独立速度模式内置强 PI 积分环，容易与高频平衡策略产生相位滞后并诱发高频抖动。本固件统一采用 MIT 阻尼速度指令（`Kp = 0`, `Kd = 0.24`, `v_des`）并在 `500 Hz` 内环叠加零滞后机身俯仰角速度阻尼，实测平地定点与落地抗冲击更稳定。

</details>

<details>
<summary><b>3. 单片 STM32H723 跑强化学习神经网络算力够用吗？</b></summary>

绰绰有余。四模式主网（FP32，186 维输入 → 6 维输出）Flash 权重约 `350 KB`、运行静态 RAM `< 4 KB`，在 STM32H723（480 MHz + 硬件双精度 FPU + I/D-Cache）下单步推理耗时 **`< 0.5 ms`**，直接内联在 `500 Hz`（`2 ms` 周期）主任务中每 5 拍执行一次（`100 Hz`），CPU 仍有充裕余量。

</details>

<details>
<summary><b>4. 复刻时如果不小心按 CAD 装成了「前高后矮」需要拆机吗？</b></summary>

完全不需要拆机。只需在 [`dm_motor.c`](03_软件_Software/01_STM32H723实机固件/BSP/Motor/dm_motor.c) 对调前后髋注册、在 [`motor_direction.c`](03_软件_Software/01_STM32H723实机固件/BSP/Motor/motor_direction.c) 核对正方向符号，并按主控板朝向确认 [`imu_frame.c`](03_软件_Software/01_STM32H723实机固件/BSP/IMU/imu_frame.c) 前向轴即可。

</details>

<details>
<summary><b>5. 前面板想加装一块屏幕，尺寸怎么选？</b></summary>

前面板（`Front_Panel_ABS_Black.STEP`，外形 `184.0 × 79.8 mm`）正面预留了 **`143.7 × 76.0 mm`**（深 `1.0 mm`、四角 `R4`）的嵌装槽，可根据需要选配外形不超过 `143 × 75 mm` 的 **4.3 寸 ~ 5.0 寸横屏模块**（不占用主控 STM32 引脚；不装屏幕也可直接使用）。

</details>

---

## 🗺️ 开发路线图（Roadmap）

- [x] CNC 6061 铝机架 + 闭链六连杆最终优化版 SolidWorks / 44 件纯加工 STEP / URDF & Isaac Lab USD
- [x] DM-MC02（STM32H723）17 引脚极简硬件方案、双路 1 Mbps FDCAN 与 ELRS CRSF 遥控接线文档
- [x] Isaac Lab 四模式课程强化学习训练环境、黄金 FP32 ONNX 权重与 STM32H723 一键导出工具链
- [x] STM32H723 500 Hz 实机部署（平地平衡、倒地自起立、动态侧身、原地爆发跳跃、上下台阶）与 3 款 SWD Python GUI
- [ ] 发布 GitHub Release（`v1.0`）附带免 Python 环境 `.exe` 上位机工具包
- [ ] 实机多级连续上台阶与更高动态障碍越障探索

---

<a id="ack"></a>
## 🙏 致谢、引用与协议

### 致谢（Acknowledgements）
1. **合肥工业大学 · 苍穹竞技机器人队（HFUT Skywalker）**：*《【RM2026-桌面串联式轮腿调试平台开源】合肥工业大学-苍穹战队》*（机械结构构型参考）
2. **复旦大学 · 星云 EGA 战队**：*《【RM2026 复旦大学星云EGA战队】平衡步兵强化学习控制训练/部署开源》*（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)，强化学习部署思路参考）
3. **Isaac Lab / `robot_lab`**、**MuJoCo**、**达妙科技（DM-MC02 / DM-J4310 / DM-H6215）**

### 引用（Citation）
如果本项目对你的研究、毕设或工程复刻有帮助，欢迎点一颗 **Star ⭐** 并按如下格式引用：

```bibtex
@misc{oyzlight2026wheel_legged_rl,
  author       = {oyzlight},
  title        = {Wheel\_legged\_RL: Open-Source Closed-Chain Wheel-Legged Robot with Isaac Lab RL and STM32H723 Sim2Real Deployment},
  year         = {2026},
  howpublished = {\url{https://github.com/oyzlight/Wheel_legged_RL}}
}
```

### 开源协议（License）
本项目基于 [MIT License](LICENSE) 开源。
