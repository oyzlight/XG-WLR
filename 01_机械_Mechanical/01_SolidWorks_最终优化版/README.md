# SolidWorks 最终优化版装配体与全套 STEP 加工包

本目录已通过 SolidWorks 路径收口整理，根目录仅保留 4 项核心内容，所有零件统一存放在 `parts/` 中，无重复文件、无路径丢失。

## 目录结构

```text
01_SolidWorks_最终优化版/
├── Robot_WLR_Final.SLDASM          # 唯一最终整机总装（31 实例 / 27 零件全部指向 parts/）
├── parts/                          # 全部 27 个 SolidWorks 零件（.SLDPRT）及自定义材料库
├── STEP_加工零件包/                 # 全机 32 个可直接发 CNC / 3D 打印的完整 STEP 零件包
│   ├── 01_机身与外壳_Chassis/       # 14 个机身、面板、电池仓、双轴支撑套、ABS 固定块及衬套件
│   ├── 02_轮腿连杆与齿轮_Legs/      # 18 个左右双侧闭链轮腿连杆、27:27 齿轮与轮毂件
│   └── previews/                   # 全部零件等轴测预览小图
└── README.md                       # 本说明文件
```

> **打开方式**：下载整个 `01_SolidWorks_最终优化版/` 文件夹后，直接用 SolidWorks（2025 及以上）双击打开 `Robot_WLR_Final.SLDASM` 即可自动加载 `parts/` 下的全部 27 个零件。若直接发 CNC / 3D 打印加工，请使用 `STEP_加工零件包/` 内的全部 32 个 `.STEP` 文件。

---

## 全套 STEP 加工清单（`STEP_加工零件包/`，共 32 个文件）

### 1. 机身、外壳与新增结构件（`01_机身与外壳_Chassis/`，14 个）

| 零件预览 | 文件名 | 零件说明 | 推荐材质 / 工艺 | 数量 |
| :---: | :--- | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Upper_Panel_Al6061_v2.jpg" width="130"> | [`Upper_Panel_Al6061_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Upper_Panel_Al6061_v2.STEP) | **上板（纯平 3.0 mm）**：含中部 T 型槽、统一 Ø3.40 M3 孔、后缘双 5.2×3.8 mm 磁铁贯通槽 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Lower_Panel_Al6061_v2.jpg" width="130"> | [`Lower_Panel_Al6061_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Lower_Panel_Al6061_v2.STEP) | **下板（3.0 mm）**：含统一 Ø3.40 M3 压块安装孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Plate_side_left_v2.jpg" width="130"> | [`Plate_side_left_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Plate_side_left_v2.STEP) | **左侧板**：含 PCD Ø20 上 3×M3 90° 沉头孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Plate_side_right_v2.jpg" width="130"> | [`Plate_side_right_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Plate_side_right_v2.STEP) | **右侧板**：含 PCD Ø20 上 3×M3 90° 沉头孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Rear_Panel_Al6061.jpg" width="130"> | [`Rear_Panel_Al6061.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Rear_Panel_Al6061.STEP) | **后板** | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Front_Panel_ABS_Black.jpg" width="130"> | [`Front_Panel_ABS_Black.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Front_Panel_ABS_Black.STEP) | **前面板（屏幕面）** | 黑色 ABS（CNC / 打印） | 1 |
| <img src="STEP_加工零件包/previews/Battery_Box_ABS_Black.jpg" width="130"> | [`Battery_Box_ABS_Black.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Battery_Box_ABS_Black.STEP) | **内置电池仓**（适配 6S 3500 mAh `135×43×42 mm`） | 黑色 ABS | 1 |
| <img src="STEP_加工零件包/previews/Center48_Inner_Support_G10_v2.jpg" width="130"> | [`Center48_Inner_Support_G10_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Inner_Support_G10_v2.STEP) | **双轴机内支撑套（绿色）**：OD 28 / ID 11.85 / L 20 mm，3×M3 端面攻丝底孔 + 底部 M3 顶丝孔 | FR4 / G10 玻璃纤维 CNC | 2 |
| <img src="STEP_加工零件包/previews/Screen_Clamp_Block_ABS_v2.jpg" width="130"> | [`Screen_Clamp_Block_ABS_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Screen_Clamp_Block_ABS_v2.STEP) | **前板固定块（单件）**：33×10×9.6 mm，3.4 mm 腰槽 + 沉头避让 | 黑色 ABS | 4 |
| <img src="STEP_加工零件包/previews/Screen_Clamp_Block_ABS_v2_4pcs.jpg" width="130"> | [`Screen_Clamp_Block_ABS_v2_4pcs.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Screen_Clamp_Block_ABS_v2_4pcs.STEP) | **前板固定块（4 件拼版）** | 黑色 ABS | 1 组 |
| <img src="STEP_加工零件包/previews/Center48_Rear_Spacer.jpg" width="130"> | [`Center48_Rear_Spacer_OD36_ID11p82_T4.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Rear_Spacer_OD36_ID11p82_T4.STEP) | **双轴外侧大垫片**（OD 36 / ID 11.82 / 厚 4 mm） | 6061 铝 / POM CNC | 2 |
| <img src="STEP_加工零件包/previews/Center48_Split_Clamp.jpg" width="130"> | [`Center48_Split_Clamp_D28_ID11p9_W7.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Split_Clamp_D28_ID11p9_W7.STEP) | **双轴外侧开口夹紧环**（OD 28 / ID 11.9 / 宽 7 mm） | 6061 铝 CNC | 2 |
| <img src="STEP_加工零件包/previews/Center48_Aluminum_Tube.jpg" width="130"> | [`Center48_Aluminum_Tube_OD11p8_ID8_L48.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Aluminum_Tube_OD11p8_ID8_L48.STEP) | **双轴固定铝管**（OD 11.8 / ID 8 / 长 48 mm） | 6061 铝管车削 | 2 |
| <img src="STEP_加工零件包/previews/Chassis_Fastening_Block.jpg" width="130"> | [`Chassis_Fastening_Block_6x6x40.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Chassis_Fastening_Block_6x6x40.STEP) | **机身连接角码方条**（6×6×40 mm） | 6061 铝 CNC（或标准件） | 8 |

### 2. 左右双侧闭链轮腿连杆、齿轮与轮毂（`02_轮腿连杆与齿轮_Legs/`，18 个）

| 零件预览 | 左侧文件 | 右侧文件 | 零件说明 | 数量（每侧） |
| :---: | :--- | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Leg_Input_A.jpg" width="130"> | [`L_Input_A.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Input_A.STEP) | [`R_Input_A.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Input_A.STEP) | 前髋主动齿轮组件 A（27 齿） | 1 |
| <img src="STEP_加工零件包/previews/Leg_Input_B.jpg" width="130"> | [`L_Input_B.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Input_B.STEP) | [`R_Input_B.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Input_B.STEP) | 后髋主动齿轮组件 B（27 齿） | 1 |
| <img src="STEP_加工零件包/previews/Leg_Output_A.jpg" width="130"> | [`L_Output_A.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Output_A.STEP) | [`R_Output_A.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Output_A.STEP) | 同轴从动输出齿轮与连杆 A | 1 |
| <img src="STEP_加工零件包/previews/Leg_Main_B.jpg" width="130"> | [`L_Main_B.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Main_B.STEP) | [`R_Main_B.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Main_B.STEP) | 大腿主连杆 B（含从动齿轮） | 1 |
| <img src="STEP_加工零件包/previews/Leg_Coupler_29.jpg" width="130"> | [`L_Coupler_29.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Coupler_29.STEP) | [`R_Coupler_29.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Coupler_29.STEP) | 闭链短连杆（中心距 29 mm） | 1 |
| <img src="STEP_加工零件包/previews/Leg_Coupler_35.jpg" width="130"> | [`L_Coupler_35.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Coupler_35.STEP) | [`R_Coupler_35.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Coupler_35.STEP) | 闭链连杆（中心距 35 mm） | 1 |
| <img src="STEP_加工零件包/previews/Leg_Rocker_30.jpg" width="130"> | [`L_Rocker_30.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Rocker_30.STEP) | [`R_Rocker_30.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Rocker_30.STEP) | 膝部摇杆（中心距 30 mm） | 1 |
| <img src="STEP_加工零件包/previews/Leg_Lower_Leg.jpg" width="130"> | [`L_Lower_Leg.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Lower_Leg.STEP) | [`R_Lower_Leg.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Lower_Leg.STEP) | 小腿桁架连杆 | 1 |
| <img src="STEP_加工零件包/previews/Leg_Wheel.jpg" width="130"> | [`L_Wheel.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/L_Wheel.STEP) | [`R_Wheel.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/R_Wheel.STEP) | 轮毂 / 聚氨酯轮胎结构件 | 1 |

---

## 整机质量与新增紧固件清单

- **整机实测/仿真核对质量**：约 **`3.82 kg`**（含 4×DM-J4310 髋电机、2×DM-H6215 轮毂电机、6S 3500 mAh 电池与全套铝件/连杆）。
- **新增件标准紧固件**：
  - 绿色 G10 双轴支撑套（左右共 2 套）：`M3×12` 90° 沉头内六角螺丝 × 6 + `M3×6` 机米顶丝 × 2
  - 黑色 ABS 前板固定块（上下共 4 个）：`M3×10` 半圆头内六角螺丝 × 4 + `M3` 防松螺母 × 4
  - 上板后缘双磁铁槽：`5×3.8×5.2 mm` 强磁铁 × 2（AB 胶粘接固定）
