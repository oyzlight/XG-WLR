[简体中文](README.md) · **English**

# Wheel_legged_RL

![SolidWorks · Wheel_legged_RL](docs/media/wlr_motion.gif)

[Build guide](#quickstart) · [Files](#nav) · [Motion](#demo) · [Architecture](#arch) · [Specs](#specs) · [Bilibili](https://www.bilibili.com/video/BV1VfSuztE96/) · [MIT](LICENSE)

<a id="highlights"></a>

Two chassis-mounted hip motors drive each closed-chain leg. The animation shows a wheel axle being moved in the SolidWorks assembly. The STM32H723 runs the policy at 100 Hz inside a 500 Hz control loop.

<a id="quickstart"></a>
## 4-Step Replication Workflow

1. **Manufacture & Assemble**: Machine parts from `STEP_加工零件包/` (44 STEP files including alternatives) and assemble using `Robot_WLR_Final.SLDASM` and the [6-joint POM bushing diagram](01_机械_Mechanical/03_配图与爆炸演示视频/03_闭链六连杆黑色POM轴套位置标注.jpg).
2. **Wire and configure the motors.** The Damiao distribution board carries power and two CAN buses. Each bus serves three motors. Select MIT mode, set Classic CAN to 1 Mbps and assign each motor its [ESC_ID and MST_ID](02_硬件_Hardware/README.md#can). Connect the ELRS receiver to USART1.
3. **Flash & Calibrate (Zero-Keil Path)**: Flash [`WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) via DAPLink/ST-Link, then run `wlr_motor_diag_gui.py` and `wlr_zero_calib_gui.py` over SWD to verify motor health and save 4-hip zero offsets (`0xFE`).
4. **Retrain / Customize in Isaac Lab**: Drop `USD_IsaacLab/` and `closed_chain_balance/` into [`robot_lab v2.3.2`](https://github.com/fan-ziqi/robot_lab), run `train_wlr_four_mode_curriculum.py`, and export directly to STM32H723 via `export_sim2sim_and_stm32h723.py`.

---

> Before saving encoder zeros, support the chassis and confirm all six motors are disabled. Check the firmware registration table against the physical wiring. GUI labels and CAN addresses can differ.

<a id="nav"></a>
## Quick Index

| Module | Contents | Direct Links |
| :--- | :--- | :--- |
| **Mechanical Overview** | Full mechanical design & simulation assets | [`01_机械_Mechanical/README.md`](01_机械_Mechanical/README.md) |
| **SolidWorks & 44 STEPs** | Final assembly & motor-stripped machining STEPs | [Parts & Machining Guide](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) · [`Robot_WLR_Final.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) |
| **URDF & Isaac Lab USD** | `robot.urdf` (`222` STLs) + streamlined 3-file closed-loop Isaac Lab USD | [URDF/USD Guide](01_机械_Mechanical/02_URDF与USD模型/README.md) · [`robot_wlr_range_checked.usda`](01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/robot_wlr_range_checked.usda) |
| **Hardware & Pinout** | Complete BOM, 17-pin STM32H723 table, dual-FDCAN motor IDs & ELRS channels | [`02_硬件_Hardware/README.md`](02_硬件_Hardware/README.md) |
| **STM32H723 Firmware** | V8.4 RTOS + Cube.AI sources, `.ioc`, Keil project & prebuilt `WLR_Code.hex`/`.axf` | [Firmware Guide](03_软件_Software/01_STM32H723实机固件/README.md) · [`WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) |
| **RL Training & Weights** | 18-file closed-chain Isaac Lab task, training/export scripts & golden FP32 ONNX | [RL Guide](03_软件_Software/02_RL训练环境与权重/README.md) · [`GOLDEN_StageD8.onnx`](03_软件_Software/02_RL训练环境与权重/weights/wlr_four_mode_policy_GOLDEN_StageD8.onnx) |
| **PC SWD GUI Tools** | Zero calibration, 6-motor diagnostics & live telemetry/CSV logger (`pyocd`) | [GUI Guide](03_软件_Software/03_PC上位机调试工具/README.md) · [`wlr_zero_calib_gui.py`](03_软件_Software/03_PC上位机调试工具/wlr_zero_calib_gui.py) |

---

<a id="demo"></a>
## Simulation and hardware

| Robot · single step | Isaac Lab · four steps |
| :---: | :---: |
| <img src="docs/media/real_stair_up.gif" width="430" alt="Robot · single step"> | <img src="docs/media/sim_stair_ascent.gif" width="430" alt="Isaac Lab · four steps"> |

<details>
<summary>More motions · 10 clips</summary>

| Robot · Fall recovery | Simulation · inverted recovery |
| :---: | :---: |
| <img src="docs/media/real_recover.gif" width="430" alt="Robot · Fall recovery"> | <img src="docs/media/sim_recover_180.gif" width="430" alt="Simulation · inverted recovery"> |

| Robot · Standing jump | Simulation · Standing jump |
| :---: | :---: |
| <img src="docs/media/real_jump.gif" width="430" alt="Robot · Standing jump"> | <img src="docs/media/sim_jump.gif" width="430" alt="Simulation · Standing jump"> |

| Robot · Step down | Simulation · stair descent |
| :---: | :---: |
| <img src="docs/media/real_stair_drop.gif" width="430" alt="Robot · Step down"> | <img src="docs/media/sim_stair_descent.gif" width="430" alt="Simulation · stair descent"> |

| Robot · Spin | Simulation · Spin |
| :---: | :---: |
| <img src="docs/media/real_spin.gif" width="430" alt="Robot · Spin"> | <img src="docs/media/sim_spin.gif" width="430" alt="Simulation · Spin"> |

| Robot · Roll balance | Simulation · ramp jump |
| :---: | :---: |
| <img src="docs/media/real_roll_balance.gif" width="430" alt="Robot · Roll balance"> | <img src="docs/media/sim_ramp_fly.gif" width="430" alt="Simulation · ramp jump"> |

</details>

<a id="arch"></a>
## End-to-End Sim2Real Pipeline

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

<a id="specs"></a>
## Key Specifications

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
## Acknowledgements, Citation & License

- **HFUT Skywalker Team** (*RM2026 Desktop Serial Wheel-Legged Platform* — mechanical inspiration)
- **Fudan University EGA Team** ([yly-true/fudan_rl_wheel_leg](https://github.com/yly-true/fudan_rl_wheel_leg) — RL deployment inspiration)
- Special thanks to [fan-ziqi](https://github.com/fan-ziqi) for [robot_lab](https://github.com/fan-ziqi/robot_lab). Our closed-chain wheel-legged training environment builds on robot_lab v2.3.2 and Isaac Lab.
- **Isaac Lab**, **MuJoCo**, **Damiao Technology**

```bibtex
@misc{oyzlight2026wheel_legged_rl,
  author       = {oyzlight},
  title        = {Wheel\_legged\_RL: Open-Source Closed-Chain Wheel-Legged Robot with Isaac Lab RL and STM32H723 Sim2Real Deployment},
  year         = {2026},
  howpublished = {\url{https://github.com/oyzlight/Wheel_legged_RL}}
}
```

Released under the [MIT License](LICENSE).
