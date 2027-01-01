<div align="center">

<b>简体中文</b>　·　<a href="README_EN.md">English</a>

<h1>闭链轮腿机器人</h1>

在 Isaac Lab 中训练，在单颗 STM32H723 上运行强化学习策略。

<p><a href="#structure"><img width="100%" src="docs/media/wlr_motion.gif" alt="SolidWorks · 闭链轮腿机器人"></a></p>

[动作对照](#demo)　·　[快速索引](#nav)　·　[复刻指南](#quickstart)　·　[控制架构](#arch)　·　[整机参数](#specs)　·　[致谢](#ack)

</div>

<a id="demo"></a>
## 原地跳跃 · 仿真与实机

左侧为 Isaac Lab 仿真，右侧为实机慢放。对照起跳、腾空和落地后的姿态恢复。

<img src="docs/media/jump_pair.gif" width="100%" alt="仿真和实机原地跳跃慢放">

[▶ 观看完整实机演示](https://www.bilibili.com/video/BV1VfSuztE96/)　 ·　 [MIT License](LICENSE)

<details>
<summary>更多动作视频（12 段） · 台阶、起身、自旋与侧身平衡</summary>

| 实机 · 助跑跃上单级台阶 | 仿真 · 连续上四级台阶 |
| :---: | :---: |
| <img src="docs/media/real_stair_up.gif" width="430" alt="实机 · 助跑跃上单级台阶"> | <img src="docs/media/sim_stair_ascent.gif" width="430" alt="仿真 · 连续上四级台阶"> |

| 实机 · 倒地起身 | 仿真 · 倒置恢复 |
| :---: | :---: |
| <img src="docs/media/real_recover.gif" width="430" alt="实机 · 倒地起身"> | <img src="docs/media/sim_recover_180.gif" width="430" alt="仿真 · 倒置恢复"> |

| 实机 · 原地跳跃 | 仿真 · 原地跳跃 |
| :---: | :---: |
| <img src="docs/media/real_jump.gif" width="430" alt="实机 · 原地跳跃"> | <img src="docs/media/sim_jump.gif" width="430" alt="仿真 · 原地跳跃"> |

| 实机 · 单级落地 | 仿真 · 下楼梯 |
| :---: | :---: |
| <img src="docs/media/real_stair_drop.gif" width="430" alt="实机 · 单级落地"> | <img src="docs/media/sim_stair_descent.gif" width="430" alt="仿真 · 下楼梯"> |

| 实机 · 高速自旋 | 仿真 · 高速自旋 |
| :---: | :---: |
| <img src="docs/media/real_spin.gif" width="430" alt="实机 · 高速自旋"> | <img src="docs/media/sim_spin.gif" width="430" alt="仿真 · 高速自旋"> |

| 实机 · 侧身平衡 | 仿真 · 飞坡 |
| :---: | :---: |
| <img src="docs/media/real_roll_balance.gif" width="430" alt="实机 · 侧身平衡"> | <img src="docs/media/sim_ramp_fly.gif" width="430" alt="仿真 · 飞坡"> |

</details>

<a id="nav"></a>
## 快速索引

| 目标 | 先读 | 直接打开 |
| --- | --- | --- |
| **复刻机械** | [加工清单与齿轮选型](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) | [总装](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) · [44 个 STEP 文件](01_机械_Mechanical/01_SolidWorks_最终优化版/STEP_加工零件包/) |
| **连接硬件** | [物料与接线](02_硬件_Hardware/README.md) | [引脚表](02_硬件_Hardware/README.md#pins) · [电机 ID](02_硬件_Hardware/README.md#can) |
| **训练策略** | [训练与模型导出](03_软件_Software/02_RL训练环境与权重/README.md) | [闭链 USD](01_机械_Mechanical/02_URDF与USD模型/README.md) · [课程脚本](03_软件_Software/02_RL训练环境与权重/scripts/train_wlr_four_mode_curriculum.py) · [预训练权重](03_软件_Software/02_RL训练环境与权重/weights/) |
| **部署到实机** | [STM32H723 固件](03_软件_Software/01_STM32H723实机固件/README.md) | [固件与符号文件](03_软件_Software/01_STM32H723实机固件/release/) · [推理调度](03_软件_Software/01_STM32H723实机固件/Core/Src/freertos.c) |
| **标定与诊断** | [SWD 调试工具](03_软件_Software/03_PC上位机调试工具/README.md) | [四髋标定](03_软件_Software/03_PC上位机调试工具/wlr_zero_calib_gui.py) · [电机诊断](03_软件_Software/03_PC上位机调试工具/wlr_motor_diag_gui.py) · [波形](03_软件_Software/03_PC上位机调试工具/wlr_telemetry_gui.py) |

<details>
<summary>展开全部文件路径与模型入口</summary>

| 模块 | 资料 | 直接打开 |
| --- | --- | --- |
| **机械总览** | 机械结构与仿真资产入口 | [机械总览](01_机械_Mechanical/README.md) |
| **SolidWorks** | 整机总装与统一零件库 | [`Robot_WLR_Final.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) · [`parts/`](01_机械_Mechanical/01_SolidWorks_最终优化版/parts/) |
| **加工件** | 44 个 STEP 文件，含备选件 | [图解加工清单](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) · [`STEP_加工零件包/`](01_机械_Mechanical/01_SolidWorks_最终优化版/STEP_加工零件包/) |
| **URDF & USD** | 网格与 Isaac Lab 闭环模型 | [`robot.urdf`](01_机械_Mechanical/02_URDF与USD模型/URDF/robot.urdf) · [训练入口 `.usda`](01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/robot_wlr_range_checked.usda) · [说明](01_机械_Mechanical/02_URDF与USD模型/README.md) |
| **硬件与引脚** | BOM、17 引脚总表与接线图 | [**硬件与引脚说明 `README.md`**](02_硬件_Hardware/README.md) |
| **STM32 固件** | V8.4 实机源码与直刷 `.hex` | [固件说明 `README.md`](03_软件_Software/01_STM32H723实机固件/README.md) · [成品 `WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) |
| **RL 训练** | 闭链任务、脚本与策略权重 | [RL 说明 `README.md`](03_软件_Software/02_RL训练环境与权重/README.md) · [预训练 `.onnx`](03_软件_Software/02_RL训练环境与权重/weights/wlr_four_mode_policy_GOLDEN_StageD8.onnx) |
| **PC 上位机** | SWD 标定 / 诊断 / 实时波形 | [上位机说明 `README.md`](03_软件_Software/03_PC上位机调试工具/README.md) · [`wlr_zero_calib_gui.py`](03_软件_Software/03_PC上位机调试工具/wlr_zero_calib_gui.py) |

</details>

<details>
<summary><b>点击展开：仓库完整目录结构</b></summary>

```text
XG-WLR/
├── 01_机械_Mechanical/                       # 最终优化版机械全套资料
│   ├── 01_SolidWorks_最终优化版/             # Robot_WLR_Final.SLDASM + parts/ + 44 件纯加工 STEP 包与预览图
│   ├── 02_URDF与USD模型/                     # robot.urdf (222 STL) + Isaac Lab 精简 3 文件闭环 USD
│   ├── 03_配图与爆炸演示视频/                # 整机四视图、POM 轴套标注图、全局爆炸与玻纤套安装 GIF/MP4
│   └── README.md
├── 02_硬件_Hardware/                         # 核心硬件物料、STM32H723 17 引脚总表、双 CAN 电机 ID 与 ELRS 通道
│   └── README.md
├── 03_软件_Software/                         # STM32H723 实机固件、Isaac Lab RL 训练/权重与 SWD 上位机
│   ├── 01_STM32H723实机固件/                 # V8.4 源码、.ioc、Keil 工程及成品 WLR_Code.hex / .axf
│   ├── 02_RL训练环境与权重/                  # 自研闭链六连杆 Isaac Lab 任务、训练/导出脚本与黄金 ONNX 权重
│   ├── 03_PC上位机调试工具/                  # 零点标定 / 电机诊断 / 实时波形与 CSV 录波 3 款 Python SWD GUI
│   └── README.md
├── docs/media/                               # 首页联动动图与 12 组仿真/实机 Sim2Real 演示 GIF
├── README.md                                 # 中文主页文档
├── README_EN.md                              # English Documentation
└── LICENSE                                   # MIT License
```

</details>

<a id="quickstart"></a>
## 四步复刻指南

| 步骤 | 操作 | 对照资料 |
| --- | --- | --- |
| **01 机械装配** | 先选齿轮版本，再按清单加工。前髋优先选 11.5 mm 矮齿轮（0 mm 免垫片直装）配中间 3.0 mm 垫圈，后髋用 21.4 mm 高齿轮（0 mm 免垫片直装），前后均 100% 零误差对齐。 | [装配与加工清单](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) |
| **02 接线与配置** | 六台电机通过达妙轮足分电板接入两条 CAN 总线，每侧三台。电机选 MIT 模式，CAN 速率设为 1 Mbps。按表逐台设置 ESC_ID 和 MST_ID，ELRS 接收机接 USART1。 | [引脚表](02_硬件_Hardware/README.md#pins) · [电机 ID](02_硬件_Hardware/README.md#can) |
| **03 烧录与标定** | 烧录固件，使用同一构建的 AXF 文件。固定机身并确认六台电机失能、自启锁停后，按机械参考位标定四髋，逐台回读零点。 | [固件](03_软件_Software/01_STM32H723实机固件/README.md) · [标定工具](03_软件_Software/03_PC上位机调试工具/README.md) |
| **04 验证与训练** | 先核对电机方向和传感器坐标。需要重新训练时，使用闭链 USD 和课程训练脚本，导出模型后核对观测与动作顺序。 | [仿真模型](01_机械_Mechanical/02_URDF与USD模型/README.md) · [训练与导出](03_软件_Software/02_RL训练环境与权重/README.md) |

> **标定前请核对映射。** 上位机显示的编号、固件槽位和总线地址可能不同。请对照[电机注册代码](03_软件_Software/01_STM32H723实机固件/BSP/Motor/dm_motor.c)与实际接线，无法确认时保持失能。

<a id="highlights"></a>

每条腿的两台髋电机分别驱动短曲柄和大腿主连杆。两个闭环共同确定轮轴的位置，膝关节无需单独安装电机。

<a id="arch"></a>
## 控制架构

| 环节 | 数据与控制 |
| --- | --- |
| 观测 | 每帧 35 维。最近 5 帧与 11 维任务条件拼成 186 维输入，首尾相隔 40 ms。 |
| 推理 | 主网络由 X-CUBE-AI 生成。固件按任务选择主网络或专用网络，输出 4 个髋角目标与 2 个轮速目标。 |
| 执行 | 实机采用 MIT 控制。仿真中另有轮心力控制分支，按 τ = JᵀF 将轮心力映射为髋关节力矩。 |

[观测构造](03_软件_Software/01_STM32H723实机固件/Core/Src/policy_observation.c) · [仿真控制](03_软件_Software/02_RL训练环境与权重/isaac_lab_task/closed_chain_balance/balance_env.py) · [实机调度](03_软件_Software/01_STM32H723实机固件/Core/Src/freertos.c)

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

<a id="structure"></a>
## 整机结构预览与 3D 爆炸演示

### 总装视图

| 机身俯视与前上等轴测特写 | 整机四视图 |
| :---: | :---: |
| <img src="01_机械_Mechanical/03_配图与爆炸演示视频/01_整机俯视与等轴测特写.jpg" width="440" alt="整机俯视与等轴测特写"> | <img src="01_机械_Mechanical/03_配图与爆炸演示视频/02_整机四视图.jpg" width="440" alt="整机四视图"> |

### 拆解与装配

| 全机全局爆炸演示（18 秒） | 侧板 × 绿色玻纤内支撑套与同轴齿轮 10 步完整安装演示（31 秒） |
| :---: | :---: |
| <img src="01_机械_Mechanical/03_配图与爆炸演示视频/整机全局爆炸演示.gif" width="440" alt="整机全局爆炸演示"> | <img src="01_机械_Mechanical/03_配图与爆炸演示视频/侧板与玻纤套安装演示.gif" width="440" alt="侧板与玻纤套安装演示"> |
| [下载 720p 原视频：整机全局爆炸演示.mp4](01_机械_Mechanical/03_配图与爆炸演示视频/整机全局爆炸演示.mp4) | [下载 720p 原视频：侧板与玻纤套安装演示.mp4](01_机械_Mechanical/03_配图与爆炸演示视频/侧板与玻纤套安装演示.mp4) |

> 更多高清渲染图与闭链六连杆全部 每侧 6 处黑色 POM 轴套位置标注见 [`01_机械_Mechanical/03_配图与爆炸演示视频/`](01_机械_Mechanical/03_配图与爆炸演示视频/)。

---

<a id="specs"></a>
## 整机核心参数与装配提醒

| 项目 | 规格 / 参数 |
| :--- | :--- |
| **腿部构型** | 双侧对称闭链六连杆 + 外置 27:27 反向 1:1 齿轮传动（双髋独立驱动、同轴输出，无膝电机） |
| **髋关节电机（×4）** | **达妙 DM-J4310-2EC V1.1**（实机现用，额定 `3.0 Nm` / 峰值 `7.0 Nm`）/**复刻推荐同价位 V1.2**（额定 `3.5 Nm` / 峰值 `12.5 Nm`，24 V 空载同为 `200 rpm`，MIT 模式；详见 [硬件选型说明](02_硬件_Hardware/README.md#bom)） |
| **轮毂电机（×2）** | **达妙 DM-H6215**（24 V，直驱 1:1，额定 `1 Nm` / 峰值 `2 Nm`，空载 `320 rpm`，MIT 速度阻尼模式）+ `Ø80×30 mm` **PU 聚氨酯轮胎** |
| **主控与传感** | **达妙 DM-MC02（STM32H723VGT6 @ 480 MHz）**，板载 BMI088 IMU（SPI2），双路 1 Mbps FDCAN，ELRS/CRSF 遥控（USART1 420k DMA） |
| **供电与总重** | **6S 2200 mAh** 航模锂电池（兼容仓体 `135 × 43 × 42 mm`），实机含电池总重约 **`4.2 kg`** |
| **核心结构件** | 6061 铝 CNC（上下后侧板与连杆）+ **FR4/G10 玻璃纤维**（双轴机内支撑套）+ 黑色 ABS（前面板与 4×前板压块）+ 白色 POM（4×外置防撞滚轮） |
| **核心紧固件** | 连杆关节：3 款黑色 POM 台阶轴套（每侧 2 大 + 4 统一小轴套）+ **304 M4 不锈钢子母铆螺丝对接** + 两侧 **`304 M4×12×0.8` 垫片**；后板：**304 小 1 寸合页 ×2** + 钕铁硼方块磁铁 **`5×5×3 mm` ×4**（上下板各 2 颗配对吸合，**AB 胶固定**）；G10 绿色双轴支撑套与双轴固定铝管：`M3×12` 沉头 ×6 + `M3×6` 顶丝 ×2（**支撑套与铝管配合面同步涂抹 AB 胶固定防松**）；前板压块：`M3×10` 半圆头 + 防松螺母 ×4 |

> [!TIP]
> **髋关节电机复刻推荐（DM-J4310-2EC V1.2）与理论跳跃高度估计**
> 作者实机使用 **DM-J4310-2EC V1.1**（峰值 `7.0 Nm`，24 V 空载 `200 rpm`，实测轮底跳高约 `15 ~ 18 cm`）。目前**同价位 V1.2** 尺寸与接口兼容且峰值扭矩提升至 **`12.5 Nm`（+78.6%）**、额定扭矩 `3.5 Nm`，强烈建议复刻直接选 V1.2。在同 24 V、同 `200 rpm` 转速上限下，V1.2 在短行程蹬伸中可更充分逼近转速上限（约 `170 ~ 185 rpm` 离地），配合收腿与对应策略微调，**理论轮底跳跃高度预计可达 `22 ~ 28 cm`**（较 V1.1 提升约 `35% ~ 50%`，单步跃上 `20 ~ 25 cm` 台阶裕度充足，详见 [硬件选型与参数对比](02_硬件_Hardware/README.md#bom)）。

> [!IMPORTANT]
> **装机与电机接线提醒（前髋矮齿 / 后髋高齿）**
> 实机前进方向上 **前髋（`HIP_1` / `Input_A`）为矮齿轮**，**后髋（`HIP_2` / `Input_B`）为高齿轮**；SolidWorks 总装 `Robot_WLR_Final.SLDASM` 前后面板方向与实机互为前后镜像。如果复刻时按 CAD 装成了**「前高后矮」**，**无需拆机改结构，只需修改固件 `dm_motor.c` / `motor_direction.c` / `imu_frame.c` 对应映射即可**。

> 配套传统控制仿真仓库（MuJoCo LQR / VMC）：[oyzlight/mujoco-lqr-vmc-wheel-legged-robot](https://github.com/oyzlight/mujoco-lqr-vmc-wheel-legged-robot)

---

<a id="faq"></a>
## 常见问题（FAQ）

<details>
<summary><b>1. 没有安装 Keil 或 STM32CubeMX，能直接复刻并调试吗？</b></summary>

可以。直接用 DAPLink / ST-Link 烧录 [`03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex)，再安装 `pyocd` 与 `pyelftools` 运行 3 款 Python SWD GUI 工具（自动加载配套 `WLR_Code.axf`），即可完成四髋零点标定、6 电机诊断与实时波形监控。

</details>

<details>
<summary><b>2. 为什么两颗 DM-H6215 轮毂电机也使用 MIT 模式，而不是达妙独立“速度模式”？</b></summary>

达妙独立速度模式内置强 PI 积分环，容易与高频平衡策略产生相位滞后并诱发高频抖动。本固件统一采用 MIT 阻尼速度指令（`Kp = 0`, `Kd = 0.24`, `v_des`）并在 `500 Hz` 内环叠加机身俯仰角速度阻尼，实测平地定点与落地抗冲击更稳定。

</details>

<details>
<summary><b>3. 单片 STM32H723 跑强化学习神经网络算力够用吗？</b></summary>

本项目的 STM32H723 在 500 Hz 主控制任务中每 5 个周期执行一次策略推理。换用新模型时，请重新核对激活缓冲区、权重大小与板上推理耗时。

</details>

<details>
<summary><b>4. 复刻时如果不小心按 CAD 装成了「前高后矮」需要拆机吗？</b></summary>

完全不需要拆机。只需在 [`dm_motor.c`](03_软件_Software/01_STM32H723实机固件/BSP/Motor/dm_motor.c) 对调前后髋注册、在 [`motor_direction.c`](03_软件_Software/01_STM32H723实机固件/BSP/Motor/motor_direction.c) 核对正方向符号，并按主控板朝向确认 [`imu_frame.c`](03_软件_Software/01_STM32H723实机固件/BSP/IMU/imu_frame.c) 前向轴即可。

</details>

<details>
<summary><b>5. 前面板想加装一块屏幕，尺寸怎么选？</b></summary>

前面板（`Front_Panel_ABS_Black.STEP`，外形 `184.0 × 79.8 mm`）正面预留了 **`143.7 × 76.0 mm`**（深 `1.0 mm`、四角 `R4`）的嵌装槽，可根据需要选配外形不超过 `143 × 75 mm` 的 **4.3 寸 ~ 5.0 寸横屏模块**（不占用主控 STM32 引脚；不装屏幕也可直接使用）。
![Uploading image.png…]()

<p><img src="docs/media/front_screen_demo.jpg" width="480" alt="前面板加装屏幕效果演示"></p>

</details>

---

## 开发路线图（Roadmap）

- [x] CNC 6061 铝机架 + 闭链六连杆最终优化版 SolidWorks / 44 件纯加工 STEP / URDF & Isaac Lab USD
- [x] DM-MC02（STM32H723）17 引脚极简硬件方案、双路 1 Mbps FDCAN 与 ELRS CRSF 遥控接线文档
- [x] Isaac Lab 四模式课程强化学习训练环境、预训练 FP32 ONNX 权重与 STM32H723 一键导出工具链
- [x] STM32H723 500 Hz 实机部署（平地平衡、倒地自起立、动态侧身、原地爆发跳跃、上下台阶）与 3 款 SWD Python GUI
- [ ] 发布 GitHub Release（`v1.0`）附带免 Python 环境 `.exe` 上位机工具包
- [ ] 实机多级连续上台阶与更高动态障碍越障探索

---

<a id="ack"></a>
## 致谢、引用与协议

### 致谢（Acknowledgements）
1. **合肥工业大学 · 苍穹竞技机器人队（HFUT Skywalker）**：*《【RM2026-桌面串联式轮腿调试平台开源】合肥工业大学-苍穹战队》*（机械结构构型参考）
2. **复旦大学 · 星云 EGA 战队**：*《【RM2026 复旦大学星云EGA战队】平衡步兵强化学习控制训练/部署开源》*（[yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)，强化学习部署思路参考）
3. 特别感谢范佬（[fan-ziqi](https://github.com/fan-ziqi)）开源的 [robot_lab](https://github.com/fan-ziqi/robot_lab)。本项目基于 robot_lab v2.3.2 和 Isaac Lab 构建闭链轮腿机器人的强化学习训练环境。
4. **Isaac Lab**、**MuJoCo**、**达妙科技（DM-MC02 / DM-J4310 / DM-H6215）**

### 引用（Citation）
如果本项目对你的研究、毕设或工程复刻有帮助，欢迎点一颗 **Star ⭐** 并按如下格式引用：

```bibtex
@misc{oyzlight2026wheel_legged_rl,
  author       = {oyzlight},
  title        = {Wheel\_legged\_RL: Open-Source Closed-Chain Wheel-Legged Robot with Isaac Lab RL and STM32H723 Sim2Real Deployment},
  year         = {2026},
  howpublished = {\url{https://github.com/oyzlight/XG-WLR}}
}
```

### 开源协议（License）
本项目基于 [MIT License](LICENSE) 开源。
