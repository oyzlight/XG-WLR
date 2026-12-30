> [← 返回软件目录](../README.md) · [主页](../../README.md) · [⚡ 硬件与引脚](../../02_硬件_Hardware/README.md) · [RL 训练与权重](../02_RL训练环境与权重/README.md) · [PC 上位机](../03_PC上位机调试工具/README.md)

# ⚙️ STM32H723 实机部署固件（WLR_Code · V8.4）

本目录为运行在 **达妙 DM-MC02（STM32H723VGT6 @ 480 MHz）** 上的实机闭环控制与强化学习推理固件。为了保持仓库轻量，已剔除 240 MB 的 STM32 官方标准库缓存和 129 MB 编译中间产物，**保留全部自研源码、CubeMX 配置、Keil 工程文件以及可直接烧录的成品 `.hex` / `.axf`**。

---

## 📂 目录结构

```text
01_STM32H723实机固件/
├── BSP/
│   ├── IMU/                            # BMI088 加速度计/陀螺仪 SPI2 驱动、Mahony 姿态解算、机体系 -90° 映射
│   └── Motor/                          # 达妙 DM-J4310 / DM-H6215 FDCAN 驱动、ID 注册与方向符号表
├── Core/
│   ├── Inc/                            # 头文件 + 闭链正运动学 wlr_fk_stm32.h + 3 个专职 C99 MLP 头
│   └── Src/                            # main.c / freertos.c / crsf.c / fdcan.c / spi.c / policy_observation.c 等
├── X-CUBE-AI/App/                      # STM32Cube.AI 生成的四模式主网络 C 代码与 FP32 权重 (fourmoder*)
├── MDK-ARM/
│   ├── WLR_Code.uvprojx                # Keil MDK-ARM V5 工程文件
│   └── startup_stm32h723xx.s           # STM32H723 启动汇编
├── release/
│   ├── WLR_Code.hex                    # ✅ 实机跳台验证版成品固件（可直接 SWD 烧录）
│   └── WLR_Code.axf                    # ✅ 配套 ELF 符号表（供 03_PC上位机调试工具 通过 SWD 解析变量）
├── WLR_Code.ioc                        # STM32CubeMX 6.15.0 工程配置（含 X-CUBE-AI 10.2.0）
└── README.md                           # 本说明文档
```

---

## 🔥 方式一：免编译直接烧录（最快上手）

如果你的硬件接线与 [硬件与引脚说明](../../02_硬件_Hardware/README.md) 一致，无需安装 Keil 或 STM32CubeMX：

1. 使用 DAPLink / ST-Link 连接 DM-MC02 右下角 4-pin **SWD** 接口（`PA13 / PA14 / GND / 3V3`）。
2. 通过 **pyOCD / STM32CubeProgrammer / J-Flash** 直接烧录 [`release/WLR_Code.hex`](release/WLR_Code.hex)：
   ```bash
   pyocd flash -t stm32h723vgtx release/WLR_Code.hex
   ```
3. 烧录完成后即可直接运行 [`../03_PC上位机调试工具/`](../03_PC上位机调试工具/) 中的零点标定与诊断工具（默认自动加载 `release/WLR_Code.axf`）。

---

<a id="build"></a>
## 🛠️ 方式二：二次开发与 Keil 编译步骤

仓库未提交体积极大的官方 `Drivers/` 与 `Middlewares/` 静态库，按以下 3 步即可完整还原可编译工程：

1. 安装 **STM32CubeMX（≥ 6.15.0）**，并在 Software Packs 中安装 **STM32Cube FW_H7（V1.12.1）** 与 **X-CUBE-AI（V10.2.0）**。
2. 用 STM32CubeMX 打开本目录的 **`WLR_Code.ioc`**（如需重新导入 ONNX，指向 `../02_RL训练环境与权重/weights/wlr_four_mode_policy_GOLDEN_StageD8.onnx`，压缩选 `None` 保持 FP32），点击右上角 **`GENERATE CODE`** —— CubeMX 会自动补全 `Drivers/`（HAL + CMSIS）和 `Middlewares/`（FreeRTOS + ST AI Runtime），并保留 `USER CODE` 区域内的全部自研代码。
3. 使用 **Keil MDK-ARM V5（AC6 / ARM Compiler 6）** 打开 `MDK-ARM/WLR_Code.uvprojx` 编译下载即可。

> [!NOTE]
> 生成代码时若 CubeMX 覆盖了 `X-CUBE-AI/App/fourmoder_data_params.c`，可直接使用仓库中的原版文件还原（实机主网权重已烘焙在 `fourmoder_data_params.c` 中，3 个技能专职头直接以静态 `const float` 阵列写在 `Core/Inc/wlr_*_head.h` 内）。

---

<a id="gear-note"></a>
## ⚠️ 前后髋齿轮高低与方向映射说明

- **实机机械装法（按前进正方向）**：
  - **`HIP_1`（`Input_A`）= 前髋矮齿轮**（内层主动齿，优先选 11 mm 版，12.5 mm 为 CAD 备选，实际零点偏置 `X = +0.26261 rad` / `+15.047°`）
  - **`HIP_2`（`Input_B`）= 后髋高齿轮**（外层 `21.4 mm` 光滑圆柱加长齿，实际零点偏置 `X = -0.47976 rad` / `-27.488°`）
- **若你的实机装成了「前高后矮」或左右总线互换**：**无需拆机改机械结构**，只需修改以下 3 处代码重新编译：
  1. [`BSP/Motor/dm_motor.c`](BSP/Motor/dm_motor.c) 中 `DM_MotorAll_Init()`：调整 `DM_MotorRegister(1..6, ...)` 与 CAN1/CAN2、ESC_ID 的绑定关系；
  2. [`BSP/Motor/motor_direction.c`](BSP/Motor/motor_direction.c) 中 `motor_sign[1..6]`：按手掰齿轮方向核对 `+1 / -1`；
  3. [`BSP/IMU/imu_frame.c`](BSP/IMU/imu_frame.c) 中 `IMUFrame_SensorToBody()`：按主控板实际摆放朝向核对机身前向 `+X` 与左向 `+Y`（当前配置为板载 BMI088 绕 `+Z` 旋转 `-90°`：`bx = +sy, by = -sx, bz = +sz`）。

---

## 📐 观测空间、零点标定与 MIT 增益速查

- **策略输入 `obs[186]`**：`5 帧 × 35 维历史观测`（角速度×0.25、投影重力、速度/转向/腿高指令、4 髋策略角、6 电机角速度×0.1、上一拍 6 维动作、由 `wlr_fk_stm32.h` 解析算得的左右腿支撑高度/错位与轮式估计车速）+ `11 维模式条件向量`。
- **零点标定姿势**：四髋失能后，将左右腿折叠至与侧板上平面/下腿相切的机械参考位，通过 `wlr_zero_calib_gui.py` 发送 `0xFE` 写入电机 Flash；固件自动执行 `q_policy = q_real - X`（`X_hip1 = +0.26261 rad`, `X_hip2 = -0.47976 rad`）。
- **统一 MIT 控制参数**：
  - **4× 髋电机 `DM-J4310`**：常态 `Kp = 50.0, Kd = 2.0`（跳跃蹬伸/腾空切 `Kp = 80.0`，落地缓冲自适应阻尼，爆发软限幅 `6.8 Nm`）；
  - **2× 轮电机 `DM-H6215`**：MIT 阻尼速度模式 `Kp = 0.0, Kd = 0.24`（常态额定 `1.0 Nm`，恢复/跳跃放开至 `1.7 ~ 2.0 Nm`，内环叠加 500 Hz 零滞后俯仰角速度阻尼）。

---

## 🛡️ 内置安全守卫与故障码速查

在 `wlr_motor_diag_gui.py` 中可实时读取 `policy_zero_pose_error` 与 `policy_six_error`：

| 状态机 | 故障码 | 含义 |
| :--- | :---: | :--- |
| **`policy_zero_pose_error`** | `8 / 12` | 髋电机使能超时 / 掉线或电机自身报故障（欠压/过温/过载） |
| **`policy_zero_pose_error`** | `13 / 14 / 17` | 归零跟踪超差 / 髋力矩转速超限 / 目标角越界 |
| **`policy_six_error`** | `12` | 姿态角速度超限或跌倒恢复超时保护 |
| **`policy_six_error`** | `13` | 轮毂 MIT 预测力矩保护 |
| **`policy_six_error`** | `14` | **悬空 / 拎起失载空转保护**（四髋总支撑力矩 `< 1.45 Nm` 且双轮空转超速自动断电） |

> 发生任何保护停机或正常退出时，固件会自动冻结 AXI SRAM 中的 **`1024 × 48`（100 Hz / 10.24 s）环形黑匣子录波** `policy_fall_trace` 并刷出 D-Cache，可通过 SWD 读取定位问题。
