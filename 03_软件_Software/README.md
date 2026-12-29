> [← 返回仓库主页](../README.md) · [🔧 机械目录](../01_机械_Mechanical/) · [⚡ 硬件与引脚](../02_硬件_Hardware/README.md)

# 💻 强化学习训练、STM32H723 实机固件与上位机工具

本目录包含串联闭链轮腿机器人（`Wheel_legged_RL`）的**完整软件开源栈**，覆盖从 **Isaac Lab 强化学习训练 → ONNX / C99 权重导出 → STM32H723 实机 500 Hz 闭环部署 → PC 端 SWD 标定与遥测监控** 的全链路代码，已去除全部冗余编译缓存与本机路径（总大小约 `7.5 MB`）。

---

## 📂 子目录索引

| 模块目录 | 核心内容 | 关键入口 |
| :--- | :--- | :--- |
| [**`01_STM32H723实机固件/`**](01_STM32H723实机固件/) | DM-MC02（STM32H723VGT6）V8.4 实机控制与推理源码、CubeMX `.ioc`、Keil 工程与可直接烧录的成品固件 | [`README.md`](01_STM32H723实机固件/README.md) · [`WLR_Code.hex`](01_STM32H723实机固件/release/WLR_Code.hex) · [`freertos.c`](01_STM32H723实机固件/Core/Src/freertos.c) |
| [**`02_RL训练环境与权重/`**](02_RL训练环境与权重/) | 自研闭链六连杆 Isaac Lab 任务（18 文件）、课程训练脚本、STM32H723 一键导出脚本与黄金权重 | [`README.md`](02_RL训练环境与权重/README.md) · [`closed_chain_balance/`](02_RL训练环境与权重/isaac_lab_task/closed_chain_balance/) · [`weights/`](02_RL训练环境与权重/weights/) |
| [**`03_PC上位机调试工具/`**](03_PC上位机调试工具/) | 3 款基于 CMSIS-DAP SWD 非侵入式附着的 Python 图形化调试工具（零点标定 / 电机诊断 / 实时波形与 CSV 录波） | [`README.md`](03_PC上位机调试工具/README.md) · [`wlr_zero_calib_gui.py`](03_PC上位机调试工具/wlr_zero_calib_gui.py) · [`wlr_telemetry_gui.py`](03_PC上位机调试工具/wlr_telemetry_gui.py) |

> 配套传统控制（MuJoCo LQR / VMC 仿真）仓库：[oyzlight/mujoco-lqr-vmc-wheel-legged-robot](https://github.com/oyzlight/mujoco-lqr-vmc-wheel-legged-robot)

---

## 🧠 实机控制与推理架构

```mermaid
flowchart LR
    subgraph SENS["500 Hz 感知与指令输入 (2 ms)"]
        IMU["板载 BMI088 IMU<br/>SPI2 @ 2.5 MHz"]
        MOT_RX["6 电机编码器反馈<br/>FDCAN1 / FDCAN2 @ 1 Mbps"]
        RC["ELRS CRSF 遥控<br/>USART1 DMA @ 420k"]
    end

    subgraph CTRL["STM32H723VGT6 @ 480 MHz (FreeRTOS StartMotorTask)"]
        FK["解析闭链正运动学 wlr_fk_stm32.h<br/>5 帧历史观测 186 维拼装"]
        AI["100 Hz 策略内联推理 (每 5 拍)<br/>X-CUBE-AI 四模式主网 + 3 专职 MLP 头"]
        LOOP["500 Hz 执行与安全守卫<br/>零滞后俯仰阻尼 · 力矩限幅 · 跌倒自恢复 · 离地断电"]
    end

    subgraph ACT["执行与监控"]
        MOT_TX["6 路达妙 MIT 指令<br/>4×DM-J4310 + 2×DM-H6215"]
        SWD["PC 端 SWD 上位机<br/>零点标定 · 电机诊断 · 10.24 s 黑匣子"]
    end

    IMU --> FK
    MOT_RX --> FK
    RC --> LOOP
    FK --> AI --> LOOP --> MOT_TX
    LOOP -.->|"非侵入式 SWD 读取"| SWD
```

### 核心特性一览
- **零跨任务延迟架构**：100 Hz 神经网络推理直接内联在 500 Hz `StartMotorTask` 主循环中执行（单步推理耗时 `< 0.5 ms`），避免任务切换带来的相位滞后。
- **多技能统一部署**：
  - **主网（STM32Cube.AI FP32 ONNX）**：`NORMAL` 平地平衡/变速/转向/定点保持 + `RECOVER` 跌倒/180° 倒置自起立 + 交叉步；
  - **3 个轻量级 C99 专职 MLP 头**：`wlr_jump_head.h`（原地高跳）、`wlr_stairs_tall_head.h`（11~24.5 cm 全行程高腿/下台阶）、`wlr_stair_up_head.h`（定距助跑跳上 14~15 cm 台阶）。
- **完备的实机保护**：`CH6` 上电防误触与一键急停、超过 `25°` 自动无缝切入 `RECOVER` 自恢复、悬空/拎起失载自动断电（防空转飞车）、100 Hz / 10.24 s 环形黑匣子录波。

---

## 🚀 5 步快速上手（从空板到实机跳台）

1. **配置电机参数**：用达妙调试助手把 6 台电机全部设为 **`MIT 模式` + `1 Mbps Classic CAN`**，按 [硬件与引脚说明](../02_硬件_Hardware/README.md#can) 设好 `ESC_ID (0x01~0x06)` 与 `MST_ID (0x11~0x16)`。
2. **烧录固件**：连接 DAPLink / ST-Link 到 DM-MC02 的 SWD 接口，直接烧录 [`01_STM32H723实机固件/release/WLR_Code.hex`](01_STM32H723实机固件/release/WLR_Code.hex)（免装 Keil）；如需修改代码二次编译，按 [固件编译说明](01_STM32H723实机固件/README.md#build) 用 STM32CubeMX 还原官方驱动库后编译。
3. **检查电机连线与方向**：保持 `CH6` 在中/下档，运行 [`03_PC上位机调试工具/wlr_motor_diag_gui.py`](03_PC上位机调试工具/wlr_motor_diag_gui.py) 确认 6 台电机全部在线无报错；如复刻机械装成了「前高后矮」，按 [齿轮高低与改码提醒](01_STM32H723实机固件/README.md#gear-note) 调整软件映射。
4. **四髋零点标定**：将双腿手动折至收腿相切标定姿态，运行 [`wlr_zero_calib_gui.py`](03_PC上位机调试工具/wlr_zero_calib_gui.py) 一键对 4 台 DM-J4310 发送 `0xFE` 写入零点并掉电保存。
5. **遥控起立与技能解锁**：先确认 `CH6` 处于下档且 `CH7 = 下档 (NORMAL)`，将机器人放平地面后将 `CH6` 拨至上档完成自动归零起立；平地稳定后再用 `CH10` 调腿高、`CH7+CH8` 触发原地跳，或 `CH9=高 + CH7中 + CH8` 触发自动定距助跑跳台阶。
