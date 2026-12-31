> [← 返回仓库主页](../../README.md) · [总装 `Robot_WLR_Final.SLDASM`](Robot_WLR_Final.SLDASM) · [URDF 与 Isaac Lab USD](../02_URDF与USD模型/README.md) · [配图与爆炸视频](../03_配图与爆炸演示视频/)

# SolidWorks 最终优化版装配体与全套纯加工 STEP 包

本目录已通过 SolidWorks 路径收口整理，根目录仅保留 4 项核心内容；所有 `.STEP` 加工文件均已**彻底剥离电机等外购标准件并拆分为纯单件实体**，可直接发送 CNC / 车削 / 3D 打印加工厂。

## 目录结构

```text
01_SolidWorks_最终优化版/
├── Robot_WLR_Final.SLDASM          # 唯一最终整机总装（37 实例 / 29 零件全部指向 parts/，含后板双合页与 4×白色防撞滚轮）
├── parts/                          # 全部 29 个 SolidWorks 零件（.SLDPRT）及自定义材料库
├── STEP_加工零件包/                 # 全机 44 个纯单件无电机 STEP 加工包（含 2 大 1 小共 3 款实机黑色 POM 轴套与 CNC 拼版）
│   ├── 01_机身与外壳_Chassis/       # 16 个机身面板、电池仓/盖、绿色玻纤套、ABS 固定块、双轴衬套与防撞滚轮
│   ├── 02_轮腿连杆与齿轮_Legs/      # 26 个纯单件齿轮、主齿轮压盘、垫圈、同轴轴套、闭链连杆、轮毂与黑色 POM 轴套
│   ├── 03_CNC拼版参考_Nesting/      # 2 个 5 mm 腿部与 3 mm 铝板整板 CNC 拼版参考
│   └── previews/                   # 全部加工件高清等轴测预览图
└── README.md                       # 本说明文件
```

> **打开方式**：下载整个 `01_SolidWorks_最终优化版/` 文件夹后，用 SolidWorks（2025 及以上）双击打开 `Robot_WLR_Final.SLDASM` 即可自动加载 `parts/` 下全部零件（全部 12 处闭链连杆关节已装配黑色 POM 台阶轴套与 304 M4 子母铆螺丝/垫片，48 条配合全绿可自由拖拽）。直接发加工请使用 `STEP_加工零件包/`（44 个纯单件与拼版 STEP，不含任何电机模型）。

---

## 全套纯加工 STEP 清单（共 44 个文件）

### 1. 机身、外壳与新增结构件（`01_机身与外壳_Chassis/`，16 个）

| 零件预览 | 文件名 | 零件说明 | 推荐材质 / 工艺 | 整机数量 |
| :---: | :--- | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Upper_Panel_Al6061_v2.jpg" width="130"> | [`Upper_Panel_Al6061_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Upper_Panel_Al6061_v2.STEP) | **上板（纯平 3.0 mm）**：含中部 T 型槽、统一 Ø3.40 M3 孔、后缘双 `5.2×3.5 mm` 磁铁贯通槽（中心距 `122.2 mm`，配 **`5×5×3 mm`** 方块强磁，**AB 胶固定**） | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Lower_Panel_Al6061_v2.jpg" width="130"> | [`Lower_Panel_Al6061_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Lower_Panel_Al6061_v2.STEP) | **下板（3.0 mm）**：含统一 Ø3.40 M3 固定块安装孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Plate_side_left_v2.jpg" width="130"> | [`Plate_side_left_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Plate_side_left_v2.STEP) | **左侧板**：含 PCD Ø20 上 3×M3 90° 沉头孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Plate_side_right_v2.jpg" width="130"> | [`Plate_side_right_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Plate_side_right_v2.STEP) | **右侧板**：含 PCD Ø20 上 3×M3 90° 沉头孔 | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Rear_Panel_Al6061.jpg" width="130"> | [`Rear_Panel_Al6061.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Rear_Panel_Al6061.STEP) | **后板（2.5 mm）**：含底部合页孔、散热槽与顶部双磁铁贯通镂空槽（中心距 `122.2 mm` / `±61.1 mm` 与上板对齐，正方形 `5.2×5.2 mm` 从顶边向下贯通镂空；配 **`5×5×3 mm`** 方块强磁与上板正对吸合，**AB 胶固定**） | 6061 铝合金 CNC | 1 |
| <img src="STEP_加工零件包/previews/Front_Panel_ABS_Black.jpg" width="130"> | [`Front_Panel_ABS_Black.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Front_Panel_ABS_Black.STEP) | **前面板（屏幕面）** | 黑色 ABS（CNC / 打印） | 1 |
| <img src="STEP_加工零件包/previews/Battery_Box_ABS_Black.jpg" width="130"> | [`Battery_Box_ABS_Black.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Battery_Box_ABS_Black.STEP) | **内置电池仓**（实机配用 6S 2200 mAh 电池，内部兼容空间 `135×43×42 mm`） | 黑色 ABS | 1 |
| <img src="STEP_加工零件包/previews/Battery_Lid_ABS_Black.jpg" width="130"> | [`Battery_Lid_ABS_Black.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Battery_Lid_ABS_Black.STEP) | **电池仓盖** | 黑色 ABS | 1 |
| <img src="STEP_加工零件包/previews/Center48_Inner_Support_G10_v2.jpg" width="130"> | [`Center48_Inner_Support_G10_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Inner_Support_G10_v2.STEP) | **双轴机内支撑套（绿色）**：OD 28 / ID 11.85 / L 20 mm，3×M3 端面攻丝底孔 + 底部 M3 顶丝孔（**装机时与双轴固定铝管配合面同步用 AB 胶固定防松**） | FR4 / G10 玻璃纤维 CNC | 2 |
| <img src="STEP_加工零件包/previews/Screen_Clamp_Block_ABS_v2.jpg" width="130"> | [`Screen_Clamp_Block_ABS_v2.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Screen_Clamp_Block_ABS_v2.STEP) | **前板固定块（单件）**：33×10×9.6 mm，3.4 mm 腰槽 + 沉头避让 | 黑色 ABS | 4 |
| <img src="STEP_加工零件包/previews/Screen_Clamp_Block_ABS_v2_4pcs.jpg" width="130"> | [`Screen_Clamp_Block_ABS_v2_4pcs.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Screen_Clamp_Block_ABS_v2_4pcs.STEP) | **前板固定块（4 件拼版）** | 黑色 ABS | 1 组 |
| <img src="STEP_加工零件包/previews/Center48_Rear_Spacer.jpg" width="130"> | [`Center48_Rear_Spacer_OD36_ID11p82_T4.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Rear_Spacer_OD36_ID11p82_T4.STEP) | **双轴外侧大垫片**（OD 36 / ID 11.82 / 厚 4 mm） | 6061 铝 / POM CNC | 2 |
| <img src="STEP_加工零件包/previews/Center48_Split_Clamp.jpg" width="130"> | [`Center48_Split_Clamp_D28_ID11p9_W7.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Split_Clamp_D28_ID11p9_W7.STEP) | **双轴外侧开口夹紧环**（OD 28 / ID 11.9 / 宽 7 mm） | 6061 铝 CNC | 2 |
| <img src="STEP_加工零件包/previews/Center48_Aluminum_Tube.jpg" width="130"> | [`Center48_Aluminum_Tube_OD11p8_ID8_L48.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Center48_Aluminum_Tube_OD11p8_ID8_L48.STEP) | **双轴固定铝管**（OD 11.8 / ID 8 / 长 48 mm；**穿入绿色 G10 支撑套后配合顶丝与 AB 胶固定防松**） | 6061 铝管车削 | 2 |
| <img src="STEP_加工零件包/previews/Chassis_Fastening_Block.jpg" width="130"> | [`Chassis_Fastening_Block_6x6x40.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Chassis_Fastening_Block_6x6x40.STEP) | **机身连接角码方条**（6×6×40 mm） | 6061 铝 CNC（或标准件） | 8 |
| <img src="STEP_加工零件包/previews/Bumper_Roller_OD22_T5.jpg" width="130"> | [`Bumper_Roller_OD22_T5.STEP`](STEP_加工零件包/01_机身与外壳_Chassis/Bumper_Roller_OD22_T5.STEP) | **机身防撞滚轮**（OD 22 × 厚 5.0 mm，装于侧板前后下角 4 处，用于上下台阶防磕碰导轮） | POM / 白色尼龙 CNC | 4 |

---

### 2. 齿轮、同轴传动与轮腿连杆（`02_轮腿连杆与齿轮_Legs/`，26 个纯单件，已剥离全部电机）

#### 2.1 齿轮、压盘与同轴传动件

> [!IMPORTANT]
> **前后髋齿轮选型与零误差对齐说明**
> - **【实机首选（零垫片完全对齐）】**：前髋（`HIP_1 / Input_A`）选 **`11.5 mm` 光滑圆柱凸台版**（`RearMotor_DriveGear_27T_T11p5.STEP`，底凸台已加长至 `5.5 mm` + 齿宽 `6.0 mm`），后髋（`HIP_2 / Input_B`）选 **`21.4 mm` 一体高齿轮**（`Gear_Input_B_Integral_27T_L21p4.STEP`），**中间从动双齿轮与侧板之间垫 `3.0 mm` 机身侧垫圈**（`MainGear_Chassis_Washer_OD36_T3.STEP`）。**前后髋电机端均无需额外加垫片（`0 mm`）**，前髋齿面 `5.5~11.5 mm` 与中间内层齿轮 A **0.00 mm 完全对齐**，后髋齿面 `14.9~21.4 mm` 与中间外层齿轮 B（`13.9~26.5 mm`）**100% 全齿宽啮合**。
> - **【CAD 备选】**：前髋 `12.5 mm` 版（`Gear_Input_A_27T_T12p5.STEP`）配中间 `4.0 mm` 大垫片（`Center48_Rear_Spacer_OD36_ID11p82_T4.STEP`）。两套择一，勿混用。
> - 总装前后面板方向与实机互为镜像，装配后核对电机映射与方向。

![前后髋齿轮 11.5 mm + 21.4 mm + 中间 3.0 mm 垫圈轴向零误差对齐核验](../03_配图与爆炸演示视频/06_前后髋齿轮11p5mm对齐核验图.jpg)

| 零件预览 | STEP 文件 | 零件说明 | 整机数量 |
| :---: | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Leg_RearMotor_DriveGear_T11p5.jpg" width="130"> | [`RearMotor_DriveGear_27T_T11p5.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/RearMotor_DriveGear_27T_T11p5.STEP) | **【实机首选 · 零误差对齐】前髋矮主动齿轮（内层 27 齿，光滑圆柱 11.5 mm 版，`HIP_1`）**：`OD 35 × 5.5 mm` 光滑凸台 + `6.0 mm` 齿宽 + 6×M3 沉头孔，**电机端 0 mm 免垫片直装**，配套中间 `3.0 mm` 机身侧垫圈（`MainGear_Chassis_Washer_OD36_T3.STEP`）与内层从动齿轮 A `5.5~11.5 mm` 完全对齐 | 2 |
| <img src="STEP_加工零件包/previews/Leg_Gear_Input_A.jpg" width="130"> | [`Gear_Input_A_27T_T12p5.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Gear_Input_A_27T_T12p5.STEP) | **【CAD 备选 · 与上项二选一】前髋矮主动齿轮（内层 27 齿，原 CAD 12.5 mm 版）**：配套中间 `4.0 mm` 大垫片（`Center48_Rear_Spacer_OD36_ID11p82_T4.STEP`），加工时与上面 11.5 mm 版二选一即可 | 2（备选） |
| <img src="STEP_加工零件包/previews/Leg_Gear_Input_B_Integral.jpg" width="130"> | [`Gear_Input_B_Integral_27T_L21p4.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Gear_Input_B_Integral_27T_L21p4.STEP) | **后髋高主动齿轮（外层 27 齿，`HIP_2` / `Input_B`）**：`OD 35 × 14.9 mm` 光滑圆柱凸台一体拉伸至电机输出面 + `6.5 mm` 齿宽，总长 `21.4 mm`，**电机端 0 mm 免垫片直装**，100% 全齿宽啮合外层从动齿轮 B | 2 |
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
| <img src="STEP_加工零件包/previews/Leg_Rod_A_35.jpg" width="130"> | [`Connecting_Rod_A_35.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Connecting_Rod_A_35.STEP) | **闭链连杆 A**（厚 3.0 mm，中心距 60 mm，双端 Ø8 孔，与连杆 C 通用同款小轴套） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Rod_B_Rocker_30.jpg" width="130"> | [`Connecting_Rod_B_Rocker_30.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Connecting_Rod_B_Rocker_30.STEP) | **膝部摇杆连杆 B**（厚 5.0 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Rod_C_29.jpg" width="130"> | [`Connecting_Rod_C_29.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Connecting_Rod_C_29.STEP) | **闭链短连杆 C**（厚 3.0 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Wheel_Tire.jpg" width="130"> | [`Wheel_Tire_OD80_W30.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Wheel_Tire_OD80_W30.STEP) | **PU 聚氨酯轮胎 / 外轮圈**（OD 80 × 宽 30 mm，套在 DM-H6215 轮毂电机外圈） | 2 |

#### 2.3 关节黑色 POM 连杆轴套与 0.9 mm 薄垫圈

![闭链六连杆全部 6 处黑色 POM 轴套位置标注](../03_配图与爆炸演示视频/03_闭链六连杆黑色POM轴套位置标注.jpg)

> **连杆铰接紧固方式**：每边闭链六连杆共 **2 个大轴套 + 4 个同尺寸小轴套**（整机共 12 处，下表 3 款黑色 POM 轴套按实机 `.mcam` 精确 3D 实体还原），中心通孔（`ID 3.91 mm`）全部使用 **304 不锈钢 M4 子母铆螺丝（对锁螺丝）对接锁紧**，**轴套两侧各垫 1 片 `304 M4×12×0.8` 不锈钢平垫片**（主膝 `Ø15` 与摇杆 `Ø12` 大孔两侧配合 `0.9 mm` `OD 27 / OD 24` 大垫圈），顺滑无旷量。

| 零件预览 | STEP 文件 | 零件说明 | 整机数量 |
| :---: | :--- | :--- | :---: |
| <img src="STEP_加工零件包/previews/Leg_Bushing_POM_Knee15.jpg" width="130"> | [`Bushing_POM_Knee_D14p98_OD27_L12p9.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Bushing_POM_Knee_D14p98_OD27_L12p9.STEP) | **主膝大轴套（`Leg_A` ↔ `Leg_B` Ø15 孔，每边 1 个）**：两端 `OD 14.98`（5.2 / 3.7 mm）+ 中间大台肩 `OD 27.0×4.0 mm`，中心孔 `ID 3.91 mm`（总长 12.9 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Bushing_POM_Step11p98.jpg" width="130"> | [`Bushing_POM_Step11p98_OD24_ID4_L12.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Bushing_POM_Step11p98_OD24_ID4_L12.STEP) | **摇杆大轴套（`Leg_A` ↔ `Rocker_30` Ø12 孔，每边 1 个）**：两端 `OD 11.98`（5.2 / 3.7 mm）+ 中间大台肩 `OD 24.0×4.0 mm`（与主膝同为 4.0 mm 等厚），中心孔 `ID 3.91 mm`（总长 12.9 mm） | 2 |
| <img src="STEP_加工零件包/previews/Leg_Bushing_POM_Step7p99.jpg" width="130"> | [`Bushing_POM_Step7p99_OD12_ID4_L12.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Bushing_POM_Step7p99_OD12_ID4_L12.STEP) | **通用连杆小轴套（`S / C / E / D` 全 4 处 Ø8 关节统一尺寸，每边 4 个）**：两端 `OD 7.99`（5.1 / 3.1 mm）+ 中间台肩 `OD 12.0×4.0 mm`，中心孔 `ID 3.91 mm`（总长 12.2 mm） | 8 |
| <img src="STEP_加工零件包/previews/Leg_Washer_T0p9_ID4_OD24.jpg" width="130"> | [`Washer_T0p9_ID4_OD24.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Washer_T0p9_ID4_OD24.STEP) | **0.9 mm 薄垫圈（摇杆 `Ø12` 孔用）**：中心孔 Ø4 / 外径 Ø24 × 厚 0.9 mm | 4 |
| <img src="STEP_加工零件包/previews/Leg_Washer_T0p9_ID4_OD27.jpg" width="130"> | [`Washer_T0p9_ID4_OD27.STEP`](STEP_加工零件包/02_轮腿连杆与齿轮_Legs/Washer_T0p9_ID4_OD27.STEP) | **0.9 mm 薄垫圈（主膝 `Ø15` 孔用）**：中心孔 Ø4 / 外径 Ø27 × 厚 0.9 mm | 4 |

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
  - **后板磁吸快开合页（活页）与磁铁**：**304 不锈钢小 1 寸合页 × 2**（展开 `25 × 18.5 mm` / 厚度 `0.8 mm` / 轴径 `Ø4 mm` / 孔径 `Ø3.0 mm` / 孔距 `17 × 11.5 mm`，配 M3 螺丝螺母连接后板与底板）+ 钕铁硼方块强磁 **`5×5×3 mm` × 4**（2 对，上板后缘 2 颗 + 后板顶部贯通槽 2 颗，粘接前确认 N/S 极相吸配对，全部使用 **AB 胶固定**）
  - **闭链连杆铰接关节**：3 款黑色 POM 轴套（中心孔 `Ø3.91`，每边 2 大 + 4 统一小轴套，整机 12 处）+ **304 不锈钢 M4 子母铆螺丝对接** + **每处两边各 1 片 `304 M4×12×0.8` 不锈钢平垫片**（主膝与摇杆大孔加配 `0.9 mm` `OD 27 / OD 24` 大垫圈）
  - **绿色 G10 双轴支撑套与双轴固定铝管（左右共 2 套）**：`M3×12` 90° 沉头内六角螺丝 × 6 + `M3×6` 机米顶丝 × 2，**且绿色 G10 支撑套与 `Ø11.8×48 mm` 双轴固定铝管配合处需使用 AB 胶粘接固定**（防止跳跃/上下台阶冲击下松动移位）
  - **黑色 ABS 前板固定块（上下共 4 个）**：`M3×10` 半圆头内六角螺丝 × 4 + `M3` 防松螺母 × 4
