# SolidWorks 最终优化版装配体与全套纯加工 STEP 包

本目录已通过 SolidWorks 路径收口整理，根目录仅保留 4 项核心内容；所有 `.STEP` 加工文件均已**彻底剥离电机等外购标准件并拆分为纯单件实体**，可直接发送 CNC / 车削 / 3D 打印加工厂。

## 目录结构

```text
01_SolidWorks_最终优化版/
├── Robot_WLR_Final.SLDASM          # 唯一最终整机总装（33 实例 / 28 零件全部指向 parts/，含后板双合页）
├── parts/                          # 全部 28 个 SolidWorks 零件（.SLDPRT）及自定义材料库
├── STEP_加工零件包/                 # 全机 51 个纯单件无电机 STEP 加工包（含全套 4 款实机黑色 POM 轴套与 CNC 拼版）
│   ├── 01_机身与外壳_Chassis/       # 16 个机身面板、电池仓/盖、绿色玻纤套、ABS 固定块、双轴衬套与防撞滚轮
│   ├── 02_轮腿连杆与齿轮_Legs/      # 33 个纯单件齿轮、主齿轮压盘、垫圈、同轴轴套、闭链连杆、轮毂与全套黑色 POM 轴套
│   ├── 03_CNC拼版参考_Nesting/      # 2 个 5 mm 腿部与 3 mm 铝板整板 CNC 拼版参考
│   └── previews/                   # 全部加工件高清等轴测预览图
└── README.md                       # 本说明文件
```

> **打开方式**：下载整个 `01_SolidWorks_最终优化版/` 文件夹后，用 SolidWorks（2025 及以上）双击打开 `Robot_WLR_Final.SLDASM` 即可自动加载 `parts/` 下全部零件（全部 12 处闭链连杆关节已装配黑色 POM 台阶轴套与 304 M4 子母铆螺丝/垫片，48 条配合全绿可自由拖拽）。直接发加工请使用 `STEP_加工零件包/`（51 个纯单件与拼版 STEP，不含任何电机模型）。

---

## 全套纯加工 STEP 清单（共 51 个文件）

### 1. 机身、外壳与新增结构件（`01_机身与外壳_Chassis/`，16 个）

| 零件预览 | 文件名 | 零件说明 | 推荐材质 / 工艺 | 整机数量 |
| :---: | :--- | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Upper_Panel_Al6061_v2.jpg" width="130"> | [`Upper_Panel_Al6061_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Upper_Panel_Al6061_v2.STEP) | **上板（纯平 3.0 mm）**：含中部 T 型槽、统一 Ø3.40 M3 孔、后缘双 5.2×3.8 mm 磁铁贯通槽 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Lower_Panel_Al6061_v2.jpg" width="130"> | [`Lower_Panel_Al6061_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Lower_Panel_Al6061_v2.STEP) | **下板（3.0 mm）**：含统一 Ø3.40 M3 固定块安装孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Plate_side_left_v2.jpg" width="130"> | [`Plate_side_left_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Plate_side_left_v2.STEP) | **左侧板**：含 PCD Ø20 上 3×M3 90° 沉头孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Plate_side_right_v2.jpg" width="130"> | [`Plate_side_right_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Plate_side_right_v2.STEP) | **右侧板**：含 PCD Ø20 上 3×M3 90° 沉头孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Rear_Panel_Al6061.jpg" width="130"> | [`Rear_Panel_Al6061.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Rear_Panel_Al6061.STEP) | **后板** | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Front_Panel_ABS_Black.jpg" width="130"> | [`Front_Panel_ABS_Black.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Front_Panel_ABS_Black.STEP) | **前面板（屏幕面）** | 黑色 ABS（CNC / 打印） | 1 |
| <img src="STEP_加工零件包/previews/Battery_Box_ABS_Black.jpg" width="130"> | [`Battery_Box_ABS_Black.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Battery_Box_ABS_Black.STEP) | **内置电池仓**（实机配用 6S 2200 mAh 电池，内部兼容空间 `135×43×42 mm`） | 黑色 ABS | 1 |
| <img src="STEP_加工零件包/previews/Battery_Lid_ABS_Black.jpg" width="130"> | [`Battery_Lid_ABS_Black.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Battery_Lid_ABS_Black.STEP) | **电池仓盖** | 黑色 ABS | 1 |
| <img src="STEP_加工零件包/previews/Center48_Inner_Support_G10_v2.jpg" width="130"> | [`Center48_Inner_Support_G10_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Inner_Support_G10_v2.STEP) | **双轴机内支撑套（绿色）**：OD 28 / ID 11.85 / L 20 mm，3×M3 端面攻丝底孔 + 底部 M3 顶丝孔 | FR4 / G10 玻璃纤维 CNC | 2 |
| <img src="STEP_加工零件包/previews/Screen_Clamp_Block_ABS_v2.jpg" width="130"> | [`Screen_Clamp_Block_ABS_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Screen_Clamp_Block_ABS_v2.STEP) | **前板固定块（单件）**：33×10×9.6 mm，3.4 mm 腰槽 + 沉头避让 | 黑色 ABS | 4 |
| <img src="STEP_加工零件包/previews/Screen_Clamp_Block_ABS_v2_4pcs.jpg" width="130"> | [`Screen_Clamp_Block_ABS_v2_4pcs.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Screen_Clamp_Block_ABS_v2_4pcs.STEP) | **前板固定块（4 件拼版）** | 黑色 ABS | 1 组 |
| <img src="STEP_加工零件包/previews/Center48_Rear_Spacer.jpg" width="130"> | [`Center48_Rear_Spacer_OD36_ID11p82_T4.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Rear_Spacer_OD36_ID11p82_T4.STEP) | **双轴外侧大垫片**（OD 36 / ID 11.82 / 厚 4 mm） | 6061 铝 / POM CNC | 2 |
| <img src="STEP_加工零件包/previews/Center48_Split_Clamp.jpg" width="130"> | [`Center48_Split_Clamp_D28_ID11p9_W7.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Split_Clamp_D28_ID11p9_W7.STEP) | **双轴外侧开口夹紧环**（OD 28 / ID 11.9 / 宽 7 mm） | 6061 铝 CNC | 2 |
| <img src="STEP_加工零件包/previews/Center48_Aluminum_Tube.jpg" width="130"> | [`Center48_Aluminum_Tube_OD11p8_ID8_L48.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Aluminum_Tube_OD11p8_ID8_L48.STEP) | **双轴固定铝管**（OD 11.8 / ID 8 / 长 48 mm） | 6061 铝管车削 | 2 |
| <img src="STEP_加工零件包/previews/Chassis_Fastening_Block.jpg" width="130"> | [`Chassis_Fastening_Block_6x6x40.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Chassis_Fastening_Block_6x6x40.STEP) | **机身连接角码方条**（6×6×40 mm） | 6061 铝 CNC（或标准件） | 8 |
| <img src="STEP_加工零件包/previews/Bumper_Roller_OD22_T5.jpg" width="130"> | [`Bumper_Roller_OD22_T5.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Bumper_Roller_OD22_T5.STEP) | **机身防撞滚轮**（OD 22 × 厚 5.0 mm，用于上下台阶防磕碰导轮） | POM / 白色尼龙 CNC | 2~4 |

---

### 2. 齿轮、同轴传动与轮腿连杆（`02_轮腿连杆与齿轮_Legs/`，33 个纯单件，已剥离全部电机）

#### 2.1 齿轮、压盘与同轴传动件

> [!IMPORTANT]
> **前后髋齿轮高低位置提醒**：本实机采用 **前髋 = 矮齿轮（`HIP_1` / `Input_A`，内层 `12.5 mm`）**、**后髋 = 高齿轮（`HIP_2` / `Input_B`，外层 `21.4 mm` 光滑圆柱加长齿）**。`Robot_WLR_Final.SLDASM` 中前后面板方向与实机互为前后镜像；若复刻时按 CAD 装成了**「前高后矮」**同样可行，**无需拆改结构，只需在固件代码中相应修改左右/前后电机映射与方向配置即可**。

| 零件预览 | STEP 文件 | 零件说明 | 整机数量 |
| :---: | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Leg_Gear_Input_A.jpg" width="130"> | [`Gear_Input_A_27T_T12p5.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Gear_Input_A_27T_T12p5.STEP) | **前髋矮主动齿轮（内层 27 齿，`HIP_1` / `Input_A`）**：厚 12.5 mm，一体圆柱直连电机 | 2 |
| <img src="STEP_加工零件包/previews/Leg_Gear_Input_B_Integral.jpg" width="130"> | [`Gear_Input_B_Integral_27T_L21p4.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Gear_Input_B_Integral_27T_L21p4.STEP) | **后髋高主动齿轮（外层 27 齿，`HIP_2` / `Input_B`）**：`OD 35 mm` 光滑圆柱凸台一体拉伸至电机输出面，总长 21.4 mm | 2 |
| <img src="STEP_加工零件包/previews/Leg_RearMotor_DriveGear_T11.jpg" width="130"> | [`RearMotor_DriveGear_27T_T11.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/RearMotor_DriveGear_27T_T11.STEP) | **实机驱动齿（11 mm 凸台版）**（27 齿，厚 11.0 mm，来自实机配件包） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Gear_Output_A.jpg" width="130"> | [`Gear_Output_A_Inner_27T_T8.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Gear_Output_A_Inner_27T_T8.STEP) | **内侧从动输出齿轮 A**（27 齿，厚 8.0 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Gear_Output_B.jpg" width="130"> | [`Gear_Output_B_Outer_27T_T12p6.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Gear_Output_B_Outer_27T_T12p6.STEP) | **外侧从动输出齿轮 B**（27 齿，厚 12.6 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_MainGear_PressurePlate.jpg" width="130"> | [`MainGear_PressurePlate_OD42_T7p9.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/MainGear_PressurePlate_OD42_T7p9.STEP) | **主齿轮压盘**（OD 42 × 厚 7.9 mm，带 6 孔端面定位） | 2 |
| <img src="STEP_加工零件包/previews/Leg_MainGear_Chassis_Washer.jpg" width="130"> | [`MainGear_Chassis_Washer_OD36_T3.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/MainGear_Chassis_Washer_OD36_T3.STEP) | **主齿轮机身侧垫圈**（OD 36 × 厚 3.0 mm，齿轮与侧板间隔离垫圈） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Hollow_Sleeve.jpg" width="130"> | 左：[`Center48_Hollow_Sleeve_Left.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Center48_Hollow_Sleeve_Left.STEP)<br>右：[`Center48_Hollow_Sleeve_Right.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Center48_Hollow_Sleeve_Right.STEP) | **同轴空心输出轴套**（OD 36×长 20 mm，左右各 1） | 各 1 |
| <img src="STEP_加工零件包/previews/Leg_Small_Crank.jpg" width="130"> | 左：[`Center48_Small_Crank_Left.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Center48_Small_Crank_Left.STEP)<br>右：[`Center48_Small_Crank_Right.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Center48_Small_Crank_Right.STEP) | **同轴输入短曲柄**（厚 5.0 mm，左右各 1） | 各 1 |

#### 2.2 闭链轮腿连杆与轮胎

| 零件预览 | STEP 文件 | 零件说明 | 整机数量 |
| :---: | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Leg_Main_Link_A.jpg" width="130"> | 左：[`Leg_A_Main_Link_Left.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Leg_A_Main_Link_Left.STEP)<br>右：[`Leg_A_Main_Link_Right.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Leg_A_Main_Link_Right.STEP) | **大腿主桁架连杆 A**（厚 5.0 mm，左右各 1） | 各 1 |
| <img src="STEP_加工零件包/previews/Leg_Lower_Truss_B.jpg" width="130"> | 左：[`Leg_B_Lower_Truss_Left.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Leg_B_Lower_Truss_Left.STEP)<br>右：[`Leg_B_Lower_Truss_Right.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Leg_B_Lower_Truss_Right.STEP) | **小腿桁架连杆 B**（厚 5.0 mm，不含轮毂电机，左右各 1） | 各 1 |
| <img src="STEP_加工零件包/previews/Leg_Wheel_Lid.jpg" width="130"> | 左：[`Wheel_Motor_Lid_Left.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Wheel_Motor_Lid_Left.STEP)<br>右：[`Wheel_Motor_Lid_Right.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Wheel_Motor_Lid_Right.STEP) | **DM-H6215 轮毂电机固定端盖**（厚 4.0 mm，左右各 1） | 各 1 |
| <img src="STEP_加工零件包/previews/Leg_Rod_A_35.jpg" width="130"> | [`Connecting_Rod_A_35.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Connecting_Rod_A_35.STEP) | **闭链连杆 A**（厚 3.0 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Rod_B_Rocker_30.jpg" width="130"> | [`Connecting_Rod_B_Rocker_30.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Connecting_Rod_B_Rocker_30.STEP) | **膝部摇杆连杆 B**（厚 5.0 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Rod_C_29.jpg" width="130"> | [`Connecting_Rod_C_29.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Connecting_Rod_C_29.STEP) | **闭链短连杆 C**（厚 3.0 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Wheel_Tire.jpg" width="130"> | [`Wheel_Tire_OD80_W30.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Wheel_Tire_OD80_W30.STEP) | **聚氨酯轮胎 / 外轮圈**（OD 80 × 宽 30 mm） | 2 |

#### 2.3 关节黑色 POM 连杆轴套、垫片与台阶销轴

> **连杆铰接紧固方式**：连杆之间的**4 款黑色 POM 轴套**（下表前 4 项，按实机 `.mcam` 精确 3D 实体还原）分别穿入主膝 `Ø15` 孔、摇杆 `Ø12` 孔与连杆 `Ø8` 孔并填满连杆间隙，中心通孔（`ID 3.91 mm`）使用 **304 不锈钢 M4 子母铆螺丝（对锁螺丝）对接锁紧**，**轴套两侧各垫 1 片 `304 M4×12×0.8` 不锈钢平垫片**（主膝 `Ø15` 与摇杆 `Ø12` 大孔处配合 `0.9 mm` `OD 27 / OD 24` 大垫圈），顺滑无旷量。

| 零件预览 | STEP 文件 | 零件说明 | 整机数量 |
| :---: | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Leg_Bushing_POM_Knee15.jpg" width="130"> | [`Bushing_POM_Knee_D14p98_OD27_L12p9.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Bushing_POM_Knee_D14p98_OD27_L12p9.STEP) | **主膝关节双头黑色 POM 轴套（`Leg_A` ↔ `Leg_B` Ø15 孔）**：两端 `OD 14.98`（5.2 / 3.7 mm）+ 中间大台肩 `OD 27.0×4.0 mm` 填满 4 mm 间隙，中心孔 `ID 3.91 mm`（总长 12.9 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Bushing_POM_Step11p98.jpg" width="130"> | [`Bushing_POM_Step11p98_OD24_ID4_L12.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Bushing_POM_Step11p98_OD24_ID4_L12.STEP) | **摇杆关节双头黑色 POM 轴套（`Leg_A` ↔ `Rocker_30` Ø12 孔）**：两端 `OD 11.98`（5.2 / 3.7 mm）+ 中间大台肩 `OD 24.0×4.0 mm`（与主膝轴套同为 4.0 mm 等厚），中心孔 `ID 3.91 mm`（总长 12.9 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Bushing_POM_Step7p99.jpg" width="130"> | [`Bushing_POM_Step7p99_OD12_ID4_L12.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Bushing_POM_Step7p99_OD12_ID4_L12.STEP) | **连杆双头黑色 POM 轴套（Ø8 间隔关节）**：两端 `OD 7.99`（5.1 / 3.1 mm）+ 中间台肩 `OD 12.0×4.0 mm`，中心孔 `ID 3.91 mm`（总长 12.2 mm） | 2~4 |
| <img src="STEP_加工零件包/previews/Leg_Bushing_POM_SingleStep7p99.jpg" width="130"> | [`Bushing_POM_SingleStep_D7p99_OD12_L9p1.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Bushing_POM_SingleStep_D7p99_OD12_L9p1.STEP) | **连杆单阶黑色 POM 轴套（Ø8 紧贴/限位关节）**：轴颈 `OD 7.985×5.1 mm` + 端肩 `OD 12.0×4.0 mm`，中心孔 `ID 3.91 mm`（总长 9.1 mm） | 4~6 |
| <img src="STEP_加工零件包/previews/Leg_Joint_Lining.jpg" width="130"> | [`Joint_Lining_D10_L15p5.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Joint_Lining_D10_L15p5.STEP) | **关节黑色 POM 长衬套**（OD 10 × ID 4.1 × 长 15.5 mm，穿 M4 子母铆螺丝） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Rod_Shim.jpg" width="130"> | [`Connecting_Rod_Shim_D10_L11p6.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Connecting_Rod_Shim_D10_L11p6.STEP) | **连杆隔离台阶衬套**（OD 10 × 长 11.6 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Joint_Compress.jpg" width="130"> | [`Joint_Compress_Washer_D12_T2.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Joint_Compress_Washer_D12_T2.STEP) | **关节压紧垫片**（OD 12 × 厚 2.0 mm） | 4 |
| <img src="STEP_加工零件包/previews/Leg_Joint_StepPin.jpg" width="130"> | [`Joint_StepPin_D11_L9p5.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Joint_StepPin_D11_L9p5.STEP) | **关节台阶销轴**（OD 11 × 长 9.5 mm） | 4 |
| <img src="STEP_加工零件包/previews/Leg_Joint_Retainer_D11.jpg" width="130"> | [`Joint_Retainer_D11_T1p5.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Joint_Retainer_D11_T1p5.STEP) | **销轴限位挡圈 D11**（OD 11 × 厚 1.5 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Joint_Retainer_D7.jpg" width="130"> | [`Joint_Retainer_D7_T1p5.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Joint_Retainer_D7_T1p5.STEP) | **销轴限位挡圈 D7**（OD 7 × 厚 1.5 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Washer_T0p9_ID4_OD24.jpg" width="130"> | [`Washer_T0p9_ID4_OD24.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Washer_T0p9_ID4_OD24.STEP) | **0.9 mm 薄垫圈（小）**（中心孔 Ø4 / 外径 Ø24 × 厚 0.9 mm，防连杆/齿轮干涉） | 按需（约 4~8） |
| <img src="STEP_加工零件包/previews/Leg_Washer_T0p9_ID4_OD27.jpg" width="130"> | [`Washer_T0p9_ID4_OD27.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Washer_T0p9_ID4_OD27.STEP) | **0.9 mm 薄垫圈（大）**（中心孔 Ø4 / 外径 Ø27 × 厚 0.9 mm，防连杆/齿轮干涉） | 按需（约 4~8） |

---

### 3. CNC 整板拼版参考（`03_CNC拼版参考_Nesting/`，2 个）

| 拼版预览 | STEP 文件 | 拼版说明 |
| :---: | :--- | :--- |
| <img src="STEP_加工零件包/previews/Nesting_5mm_LegA_LegB.jpg" width="130"> | [`Nesting_5mm_LegA_LegB.STEP`](STEP_加工零件包/03_CNC拼版参考_Nesting/Nesting_5mm_LegA_LegB.STEP) | **5 mm 6061 铝板整板拼版**：含左右大腿 `Leg_A` ×2 + 小腿 `Leg_B` ×2，可直接整板 CNC 开料 |
| <img src="STEP_加工零件包/previews/Nesting_3mm_SidePlate_Rods_Ref.jpg" width="130"> | [`Nesting_3mm_SidePlate_Rods_Ref.STEP`](STEP_加工零件包/03_CNC拼版参考_Nesting/Nesting_3mm_SidePlate_Rods_Ref.STEP) | **3 mm 铝板连杆与侧板拼版参考**（注：拼版中的侧板为初版；如需加装绿色玻纤双轴套的 3×M3 沉头孔，请使用 `01_机身与外壳_Chassis/Plate_side_left_v2.STEP` 与 `right_v2.STEP`） |

---

## 整机质量与新增紧固件清单

- **整机实测总质量**：约 **`4.2 kg`**（含 **6S 2200 mAh** 电池、4×DM-J4310 髋电机、2×DM-H6215 轮毂电机与全套铝件/连杆）。
- **核心标准紧固件与外购五金清单**：
  - **后板磁吸快开合页（活页）**：**304 不锈钢小 1 寸合页 × 2**（展开 `25 × 18.5 mm` / 厚度 `0.8 mm` / 轴径 `Ø4 mm` / 孔径 `Ø3.0 mm` / 孔距 `17 × 11.5 mm`，配 M3 螺丝螺母连接后板与底板）+ 上板后缘磁铁 `5×3.8×5.2 mm` × 2（AB 胶固定）
  - **闭链连杆铰接关节**：4 款黑色 POM 轴套（中心孔 `Ø3.91`，配 `Ø15 / Ø12 / Ø8` 关节孔）+ **304 不锈钢 M4 子母铆螺丝对接** + **每处两边各 1 片 `304 M4×12×0.8` 不锈钢平垫片**（主膝与摇杆大孔加配 `0.9 mm` `OD 27 / OD 24` 大垫圈）
  - **绿色 G10 双轴支撑套（左右共 2 套）**：`M3×12` 90° 沉头内六角螺丝 × 6 + `M3×6` 机米顶丝 × 2
  - **黑色 ABS 前板固定块（上下共 4 个）**：`M3×10` 半圆头内六角螺丝 × 4 + `M3` 防松螺母 × 4
