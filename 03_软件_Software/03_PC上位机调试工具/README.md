> [← 返回软件目录](../README.md) · [主页](../../README.md) · [⚙️ STM32 固件](../01_STM32H723实机固件/README.md) · [⚡ 硬件与引脚](../../02_硬件_Hardware/README.md)

# 🖥️ PC 端 SWD 上位机调试工具

本目录提供 **3 款轻量级 Python Tkinter 图形化工具**，通过 **CMSIS-DAP（DAPLink）SWD 接口非侵入式附着（attach）** 到运行中的 STM32H723 主控，**无需额外串口飞线、不会暂停或复位主控**，即可完成四髋零点标定、6 电机状态诊断与实时波形/CSV 录波。

---

## 📦 环境安装

需要 Python 3.9+（自带 `tkinter`），仅依赖 2 个开源包：

```bash
pip install -r requirements.txt
```

依赖列表（[`requirements.txt`](requirements.txt)）：
- `pyocd >= 0.36.0`（CMSIS-DAP SWD 连接与内存读写）
- `pyelftools >= 0.30`（自动解析 `WLR_Code.axf` 符号地址）

> **自动查找符号表**：3 个脚本默认自动定位 [`../01_STM32H723实机固件/release/WLR_Code.axf`](../01_STM32H723实机固件/release/WLR_Code.axf)（如果你自己用 Keil 重新编译了固件，也可以在界面右上角直接浏览选择新生成的 `WLR_Code.axf`）。

---

## 🧰 工具一览与使用方式

### 1. 四髋一键失能与零点标定工具（[`wlr_zero_calib_gui.py`](wlr_zero_calib_gui.py)）

```bash
python wlr_zero_calib_gui.py
```

- **用途**：
  1. 一键失能全部 6 台电机并锁停上电自启，方便双手将双腿摆正至收腿相切标定姿态；
  2. 勾选目标 DM-J4310 髋电机，一键通过固件标定邮箱发送 `0xFE` 标定零点并写入电机 Flash 掉电保存；
  3. 标定完成后一键清除状态恢复待机（仍受遥控 `CH6` 安全联锁保护）。

### 2. 6 电机通信 & 故障诊断监控台（[`wlr_motor_diag_gui.py`](wlr_motor_diag_gui.py)）

```bash
python wlr_motor_diag_gui.py
```

- **用途**：
  - 实时显示全部 6 台电机的在线状态、位置（deg）、速度（rad/s）、力矩（Nm）、达妙内部故障码（欠压/超压/过流/过温/掉线）；
  - 同步展示 `policy_zero_pose_error`、`policy_six_error`、当前运行模式（`NORMAL / RECOVER / JUMP / STAIRS`）及自动起立阶段，装机排错必备。

### 3. 实时遥测波形示波器 & CSV 录波（[`wlr_telemetry_gui.py`](wlr_telemetry_gui.py)）

```bash
python wlr_telemetry_gui.py
```

- **用途**：
  - 实时绘制 4 路滚动波形：6 电机扭矩与四髋力矩和、三轴机体加速度与去重力前向冲击加速度 `lin_ax`、左右轮速与车速 `v_fwd`、俯仰/横滚角；
  - 支持峰值保持、暂停回看以及一键录制 CSV（默认保存至当前目录下的 `logs/` 文件夹）。

> [!TIP]
> 连接前请确保 DAPLink 已插好且未被 Keil 调试会话占用（同一时刻 SWD 只能被一个客户端附着）。如果只需看静态数据或做零点标定，建议先将遥控器 **`CH6` 拨至中/下档（急停失能）**，安全第一。
