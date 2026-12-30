<div align="center">

<a href="README.md">简体中文</a>　·　<b>English</b>

<h1>Closed-chain wheel-legged robot</h1>

Trained in Isaac Lab. The policy runs on a single STM32H723 microcontroller.

<p><a href="#structure"><img width="100%" src="docs/media/wlr_motion.gif" alt="SolidWorks · Closed-chain wheel-legged robot"></a></p>

[Sim2Real](#demo)　·　[Quick links](#nav)　·　[Build guide](#quickstart)　·　[Control](#arch)　·　[Specs](#specs)　·　[Credits](#ack)

</div>

<a id="demo"></a>
## Standing jump · simulation and hardware

Isaac Lab on the left, hardware on the right. Slow motion shows takeoff, flight and recovery after landing.

<img src="docs/media/jump_pair.gif" width="100%" alt="Standing jump comparison">

[▶ Watch the full hardware demo](https://www.bilibili.com/video/BV1VfSuztE96/)　 ·　 [MIT License](LICENSE)

<details>
<summary>12 more clips · stairs, recovery, spinning and balance</summary>

| Robot · single step | Isaac Lab · four steps |
| :---: | :---: |
| <img src="docs/media/real_stair_up.gif" width="430" alt="Robot · single step"> | <img src="docs/media/sim_stair_ascent.gif" width="430" alt="Isaac Lab · four steps"> |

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

<a id="nav"></a>
## Quick links

| Goal | Start here | Files |
| --- | --- | --- |
| **Build the robot** | [Parts and gear options](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) | [Assembly](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) · [44 STEP files](01_机械_Mechanical/01_SolidWorks_最终优化版/STEP_加工零件包/) |
| **Wire the motors** | [Hardware guide](02_硬件_Hardware/README.md) | [Pinout](02_硬件_Hardware/README.md#pins) · [Motor IDs](02_硬件_Hardware/README.md#can) |
| **Train a policy** | [Training and export](03_软件_Software/02_RL训练环境与权重/README.md) | [USD](01_机械_Mechanical/02_URDF与USD模型/README.md) · [Curriculum](03_软件_Software/02_RL训练环境与权重/scripts/train_wlr_four_mode_curriculum.py) · [Weights](03_软件_Software/02_RL训练环境与权重/weights/) |
| **Deploy to hardware** | [Firmware guide](03_软件_Software/01_STM32H723实机固件/README.md) | [HEX and AXF](03_软件_Software/01_STM32H723实机固件/release/) · [Inference](03_软件_Software/01_STM32H723实机固件/Core/Src/freertos.c) |
| **Calibrate and test** | [SWD tools](03_软件_Software/03_PC上位机调试工具/README.md) | [Calibration](03_软件_Software/03_PC上位机调试工具/wlr_zero_calib_gui.py) · [Diagnostics](03_软件_Software/03_PC上位机调试工具/wlr_motor_diag_gui.py) · [Telemetry](03_软件_Software/03_PC上位机调试工具/wlr_telemetry_gui.py) |

<details>
<summary>All file paths and model entry points</summary>

| Module | Contents | Direct Links |
| :--- | :--- | :--- |
| **Mechanical Overview** | Full mechanical design & simulation assets | [`01_机械_Mechanical/README.md`](01_机械_Mechanical/README.md) |
| **SolidWorks & 44 STEPs** | Final assembly & motor-stripped machining STEPs | [Parts & Machining Guide](01_机械_Mechanical/01_SolidWorks_最终优化版/README.md) · [`Robot_WLR_Final.SLDASM`](01_机械_Mechanical/01_SolidWorks_最终优化版/Robot_WLR_Final.SLDASM) |
| **URDF & Isaac Lab USD** | `robot.urdf` (`222` STLs) + streamlined 3-file closed-loop Isaac Lab USD | [URDF/USD Guide](01_机械_Mechanical/02_URDF与USD模型/README.md) · [`robot_wlr_range_checked.usda`](01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/robot_wlr_range_checked.usda) |
| **Hardware & Pinout** | Complete BOM, 17-pin STM32H723 table, dual-FDCAN motor IDs & ELRS channels | [`02_硬件_Hardware/README.md`](02_硬件_Hardware/README.md) |
| **STM32H723 Firmware** | V8.4 RTOS + Cube.AI sources, `.ioc`, Keil project & prebuilt `WLR_Code.hex`/`.axf` | [Firmware Guide](03_软件_Software/01_STM32H723实机固件/README.md) · [`WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) |
| **RL Training & Weights** | 18-file closed-chain Isaac Lab task, training/export scripts & golden FP32 ONNX | [RL Guide](03_软件_Software/02_RL训练环境与权重/README.md) · [`GOLDEN_StageD8.onnx`](03_软件_Software/02_RL训练环境与权重/weights/wlr_four_mode_policy_GOLDEN_StageD8.onnx) |
| **PC SWD GUI Tools** | Zero calibration, 6-motor diagnostics & live telemetry/CSV logger (`pyocd`) | [GUI Guide](03_软件_Software/03_PC上位机调试工具/README.md) · [`wlr_zero_calib_gui.py`](03_软件_Software/03_PC上位机调试工具/wlr_zero_calib_gui.py) |

</details>

<a id="quickstart"></a>
## Build guide

1. **Manufacture & Assemble**: Machine parts from `STEP_加工零件包/` (44 STEP files including alternatives) and assemble using `Robot_WLR_Final.SLDASM` and the [6-joint POM bushing diagram](01_机械_Mechanical/03_配图与爆炸演示视频/03_闭链六连杆黑色POM轴套位置标注.jpg).
2. **Wire and configure the motors.** The Damiao distribution board carries power and two CAN buses. Each bus serves three motors. Select MIT mode, set Classic CAN to 1 Mbps and assign each motor its [ESC_ID and MST_ID](02_硬件_Hardware/README.md#can). Connect the ELRS receiver to USART1.
3. **Flash and calibrate**: Flash [`WLR_Code.hex`](03_软件_Software/01_STM32H723实机固件/release/WLR_Code.hex) via DAPLink/ST-Link, then run `wlr_motor_diag_gui.py` and `wlr_zero_calib_gui.py` over SWD to verify motor health and save 4-hip zero offsets (`0xFE`).
4. **Retrain in Isaac Lab**: Drop `USD_IsaacLab/` and `closed_chain_balance/` into [`robot_lab v2.3.2`](https://github.com/fan-ziqi/robot_lab), run `train_wlr_four_mode_curriculum.py`, and export directly to STM32H723 via `export_sim2sim_and_stm32h723.py`.

> Before saving encoder zeros, support the chassis and confirm all six motors are disabled. Check the firmware registration table against the physical wiring. GUI labels and CAN addresses can differ.

<a id="highlights"></a>

Two motors on each side drive the crank and upper link through separate 1:1 gear pairs. The closed loops constrain the wheel axle without a knee motor.

<a id="arch"></a>
## Control architecture

Five 35-value observations and 11 task conditions form the 186-value input. The policy supplies targets for four hip angles and two wheel speeds. The 500 Hz motor loop runs five times per policy update.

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
<a id="structure"></a>
## Key Specifications

| Item | Specification |
| :--- | :--- |
| **Leg Topology** | Bilateral closed-chain 6-bar linkage with external 27:27 coaxial 1:1 gear drive (no knee actuator) |
| **Hip Actuators (×4)** | **Damiao DM-J4310-2EC V1.1** (used on prototype: `3.0 Nm` rated / `7.0 Nm` peak) — **V1.2 recommended for new builds** (same price & footprint, `3.5 Nm` rated / `12.5 Nm` peak, same `200 rpm` no-load @ 24 V; see [Hardware Guide](02_硬件_Hardware/README.md#bom)) |
| **Wheel Actuators (×2)** | **Damiao DM-H6215** (24 V, 1:1 direct drive, `1 Nm` rated / `2 Nm` peak, `320 rpm` no-load, MIT damping mode) + `Ø80×30 mm` PU tires |
| **Controller & Sensors** | **Damiao DM-MC02 (STM32H723VGT6 @ 480 MHz)**, onboard BMI088 IMU (SPI2), Dual 1 Mbps FDCAN, ELRS CRSF (USART1 420k DMA) |
| **Power & Total Mass** | **6S 2200 mAh LiPo** (battery bay `135 × 43 × 42 mm`), total ready-to-run mass **`~4.2 kg`** |

> [!TIP]
> **Recommended Hip Motor Upgrade (DM-J4310-2EC V1.2) & Theoretical Jump Height**
> Our prototype uses **DM-J4310-2EC V1.1** (`7.0 Nm` peak, `200 rpm` no-load @ 24 V, ~`15–18 cm` measured wheel clearance). Since **V1.2** costs the same with drop-in `57 × 46 mm` mounting and upgrades peak torque to **`12.5 Nm` (+78.6%)** (`3.5 Nm` rated, ~`4.3 kg` total mass), we strongly recommend **V1.2** for new builds. Under the same 24 V / `200 rpm` speed ceiling, V1.2 accelerates harder through the ~`11–12 cm` push stroke (reaching ~`170–185 rpm` at liftoff vs. `135–150 rpm` on V1.1), yielding an estimated **`~22–28 cm` theoretical wheel clearance** (+35–50% over V1.1, sufficient margin for `20–25 cm` single-step climbs once the jump policy is re-tuned for V1.2 torque limits).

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
  howpublished = {\url{https://github.com/oyzlight/XG-WLR}}
}
```

Released under the [MIT License](LICENSE).
