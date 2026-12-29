<div align="center">

<p align="right">
  <a href="README.md">简体中文</a> · <strong>English</strong>
</p>

# 🦾 Wheel_legged_RL

### Full-Stack Open-Source Closed-Chain Wheel-Legged Robot · From CNC Mechanics to STM32H723 RL Sim2Real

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

[✨ Highlights](#highlights) · [🎬 Sim2Real Demos](#demo) · [🧠 Architecture](#arch) · [🧭 Quick Index](#nav) · [🚀 Quickstart](#quickstart) · [⚙️ Specs](#specs) · [🙏 Acknowledgements](#ack)

</div>

---

<a id="highlights"></a>
## ✨ Overview & Highlights

**`Wheel_legged_RL`** is a full-stack open-source **coaxial closed-chain 6-bar wheel-legged robot**, spanning **CNC mechanical design (SolidWorks / 44 manufacturing-ready STEPs / URDF / Isaac Lab closed-loop USD)**, **minimal 17-pin STM32H723 hardware**, and **end-to-end RL Sim2Real deployment (Isaac Lab multi-mode curriculum + STM32Cube.AI FP32 onboard inference + non-intrusive SWD Python GUIs)**.

- **Mechanical Inspiration**: HFUT Skywalker Team open-source desktop serial wheel-legged platform (*RM2026 Desktop Wheel-Legged Platform*), upgraded to a **6061-Al CNC chassis, external 27:27 coaxial gear drive, G10 fiberglass internal shaft sleeves, ABS front clamp blocks, custom black POM stepped linkage bushings, and external POM bumper rollers** (`4.2 kg` total incl. 6S 2200 mAh battery).
- **RL Deployment Inspiration**: Fudan University EGA Team ([yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg)), trained with multi-mode curriculum PPO in **Isaac Lab** and executed natively on a single **STM32H723VGT6 (DM-MC02)** at **500 Hz control / 100 Hz inline RL inference (`< 0.5 ms` per step)**.

---

<a id="demo"></a>
## 🎬 Simulation & Real-World Sim2Real Demos

> [!TIP]
> 📺 **Full HD Real-Robot Sim2Real Video on Bilibili**: [**Watch Full Demo (BV1VfSuztE96)**](https://www.bilibili.com/video/BV1VfSuztE96/)

### 1. Real-Hardware Deployment (STM32H723 · 500 Hz Loop + 100 Hz RL)

| Real-Robot Stair Jump & Stabilize | Real-Robot Standing Jump |
| :---: | :---: |
| <img src="docs/media/real_stair_up.gif" width="430" alt="Real stair jump"> | <img src="docs/media/real_jump.gif" width="430" alt="Real standing jump"> |
| **Real-Robot Step Drop & Landing** | **Real-Robot Fall Self-Recovery** |
| <img src="docs/media/real_stair_drop.gif" width="430" alt="Real step drop"> | <img src="docs/media/real_recover.gif" width="430" alt="Real recovery"> |
| **Real-Robot High-Speed Spin** | **Real-Robot Dynamic Roll Balance** |
| <img src="docs/media/real_spin.gif" width="430" alt="Real spin"> | <img src="docs/media/real_roll_balance.gif" width="430" alt="Real roll balance"> |

### 2. Isaac Lab Multi-Mode RL Simulation

| 4-Step Continuous Stair Ascent | 180° Inverted Self-Recovery |
| :---: | :---: |
| <img src="docs/media/sim_stair_ascent.gif" width="430" alt="Sim stair ascent"> | <img src="docs/media/sim_recover_180.gif" width="430" alt="Sim 180 recovery"> |
| **9-Step Continuous Stair Descent** | **Standing Vertical Jump** |
| <img src="docs/media/sim_stair_descent.gif" width="430" alt="Sim stair descent"> | <img src="docs/media/sim_jump.gif" width="430" alt="Sim standing jump"> |
| **High-Speed In-Place Spin** | **High-Speed Ramp Launch & Landing** |
| <img src="docs/media/sim_spin.gif" width="430" alt="Sim spin"> | <img src="docs/media/sim_ramp_fly.gif" width="430" alt="Sim ramp fly"> |

---

<a id="arch"></a>
## 🧠 End-to-End Sim2Real Pipeline

```mermaid
flowchart LR
    SW["SolidWorks 2025<br/>44 Standalone STEPs"] --> USD["URDF & Isaac Lab<br/>Closed-Chain 6-Bar USD"]
    USD --> RL["Isaac Lab 4-Mode PPO<br/>186-dim Obs · Closed-Chain FK"]
    RL --> EXP["FP32 ONNX + C99<br/>Specialist Skill Heads"]
    EXP --> MCU["DM-MC02 STM32H723 @ 480 MHz<br/>500 Hz Control + 100 Hz Inline AI"]
    MCU --> MOT["Dual 1 Mbps FDCAN MIT<br/>4×DM-J4310 + 2×DM-H6215"]
    MCU -.->|"Non-Intrusive SWD"| GUI["3 Python SWD GUIs<br/>Zero Calib · Diag · Telemetry"]
```

---

<a id="nav"></a>
## 🧭 Quick Index

| Module | Contents | Direct Links |
| :--- | :--- | :--- |
| **🔧 Mechanical Overview** | Full mechanical design & simulation assets | [`01_机械_Mechanical/README.md`](01_机械_Mechanical/README.md) |
| **🔩 SolidWorks & 44 STEPs** | Final assembly (`48` green mates, `0` interference) & motor-stripped machining STEPs | [Parts & Machining Guide](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) · [`Robot_WLR_Final.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) |
| **📐 URDF & Isaac Lab USD** | `robot.urdf` (`222` STLs) + streamlined 3-file closed-loop Isaac Lab USD | [URDF/USD Guide](01_机械_Mechanical/02_URDF与USD模型/README.md) · [`robot_wlr_range_checked.usda`](01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/robot_wlr_range_checked.usda) |
| **⚡ Hardware & Pinout** | Complete BOM, 17-pin STM32H723 table, dual-FDCAN motor IDs & ELRS channels | [`02_硬件_Hardware/README.md`](02_硬件_Hardware/README.md) |
| **⚙️ STM32H723 Firmware** | V8.4 RTOS + Cube.AI sources, `.ioc`, Keil project & prebuilt `WLR_Code.hex`/`.axf` | [Firmware Guide](03_软件_Software/01_STM32H723实机固件/README.md) · [`WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) |
| **🧠 RL Training & Weights** | 18-file closed-chain Isaac Lab task, training/export scripts & golden FP32 ONNX | [RL Guide](03_软件_Software/02_RL训练环境与权重/README.md) · [`GOLDEN_StageD8.onnx`](03_软件_Software/02_RL训练环境与权重/weights/wlr_four_mode_policy_GOLDEN_StageD8.onnx) |
| **🖥️ PC SWD GUI Tools** | Zero calibration, 6-motor diagnostics & live telemetry/CSV logger (`pyocd`) | [GUI Guide](03_软件_Software/03_PC上位机调试工具/README.md) · [`wlr_zero_calib_gui.py`](03_软件_Software/03_PC上位机调试工具/wlr_zero_calib_gui.py) |

---

<a id="quickstart"></a>
## 🚀 4-Step Replication Workflow

1. **Manufacture & Assemble**: Machine parts from `STEP_加工零件包/` (44 standalone STEPs without motor models) and assemble using `Robot_WLR_Final.SLDASM` and the [6-joint POM bushing diagram](01_机械_Mechanical/03_配图与爆炸演示视频/03_闭链六连杆黑色POM轴套位置标注.jpg).
2. **Wire & Configure Motors**: Wire 6 Damiao motors onto DM-MC02's dual `XT30(2+2)` ports (`FDCAN1` right leg `0x01~0x03`, `FDCAN2` left leg `0x04~0x06`) and connect an ELRS CRSF receiver to `USART1 (PA9/PA10)` + controlled `5V (PC15)`. Set **all 6 motors to `MIT mode` + `1 Mbps Classic CAN`**.
3. **Flash & Calibrate (Zero-Keil Path)**: Flash [`WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) via DAPLink/ST-Link, then run `wlr_motor_diag_gui.py` and `wlr_zero_calib_gui.py` over SWD to verify motor health and save 4-hip zero offsets (`0xFE`).
4. **Retrain / Customize in Isaac Lab**: Drop `USD_IsaacLab/` and `closed_chain_balance/` into [`robot_lab v2.3.2`](https://github.com/fan-ziqi/robot_lab), run `train_wlr_four_mode_curriculum.py`, and export directly to STM32H723 via `export_sim2sim_and_stm32h723.py`.

---

<a id="specs"></a>
## ⚙️ Key Specifications

| Item | Specification |
| :--- | :--- |
| **Leg Topology** | Bilateral closed-chain 6-bar linkage with external 27:27 coaxial 1:1 gear drive (no knee actuator) |
| **Hip Actuators (×4)** | **Damiao DM-J4310-2EC V1.1** (24 V, 10:1 gearbox, `3 Nm` rated / `7 Nm` peak, `200 rpm` no-load, MIT mode) |
| **Wheel Actuators (×2)** | **Damiao DM-H6215** (24 V, 1:1 direct drive, `1 Nm` rated / `2 Nm` peak, `320 rpm` no-load, MIT damping mode) + `Ø80×30 mm` PU tires |
| **Controller & Sensors** | **Damiao DM-MC02 (STM32H723VGT6 @ 480 MHz)**, onboard BMI088 IMU (SPI2), Dual 1 Mbps FDCAN, ELRS CRSF (USART1 420k DMA) |
| **Power & Total Mass** | **6S 2200 mAh LiPo** (battery bay `135 × 43 × 42 mm`), total ready-to-run mass **`~4.2 kg`** |

> Companion MuJoCo LQR/VMC control repository: [oyzlight/mujoco-lqr-vmc-wheel-legged-robot](https://github.com/oyzlight/mujoco-lqr-vmc-wheel-legged-robot)

---

<a id="ack"></a>
## 🙏 Acknowledgements, Citation & License

- **HFUT Skywalker Team** (*RM2026 Desktop Serial Wheel-Legged Platform* — mechanical inspiration)
- **Fudan University EGA Team** ([yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg) — RL deployment inspiration)
- **Isaac Lab / `robot_lab`**, **MuJoCo**, **Damiao Technology**

```bibtex
@misc{oyzlight2026wheel_legged_rl,
  author       = {oyzlight},
  title        = {Wheel\_legged\_RL: Open-Source Closed-Chain Wheel-Legged Robot with Isaac Lab RL and STM32H723 Sim2Real Deployment},
  year         = {2026},
  howpublished = {\url{https://github.com/oyzlight/Wheel_legged_RL}}
}
```

Released under the [MIT License](LICENSE).
