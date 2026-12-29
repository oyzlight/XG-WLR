# 当前装配体的 URDF 分组方案

已在装配体中创建 OVO 可读取的原生选择集：base 1 个、link1–link18、joint1–joint18，ref1–ref27，以及四个 closure_ 闭环切口参考集；保存重开检查选择集成员有效。尚未导出 URDF，也未在网页端设置父子连接、限位或闭环约束。已核对本机插件导出宏：joint 选择集应选轴线几何，父子关系由后续网页端指定。具体编号见 OVO_link分组表.csv、OVO_joint父子关系表.csv 和 ovo_selection_mapping.json。

## base

将以下七个固定零部件共同选为 base_link。以机器人正常运行、各盖板关闭为建模状态。

- Fixed_Chassis-1
- Upper_Panel_Al6061-1
- Lower_Panel_Al6061-1
- Front_Panel_ABS_Black-1
- Rear_Panel_Al6061-1
- Battery_Box_ABS_Black-1
- Battery_Lid_ABS_Black-1

Fixed_Chassis 内含四个 DM4310 固定壳体、侧板、电池及板卡等。不要再把这些固定实体重复计入其他 link。

## link

每个独立刚体对应一个 link；共 base 1 个、右侧 9 个、左侧 9 个，即 19 个 link。

|当前零部件，前缀 R_ 或 L_|建议 link 名称，前缀 right_ 或 left_|内容|
|---|---|---|
|Input_A-1|motor_a_input|DM4310 A 转子、输入齿轮及同转连接件|
|Input_B-1|motor_b_input|DM4310 B 转子、输入齿轮及同转连接件|
|Output_A-1|hip_a_crank|A 输出齿轮、套筒、短曲柄|
|Main_B-1|upper_leg|B 输出齿轮、上主腿及同转连接件|
|Rocker_30-1|rocker|摇杆|
|Coupler_29-1|coupler_29|连接杆 C|
|Coupler_35-1|coupler_35|连接杆 A|
|Lower_Leg-1|lower_leg|下腿、关节及 DM-H6215 安装固定侧简化体|
|Wheel-1|wheel|独立旋转的轮胎几何体|

注意：轮胎聚氨酯材质与 DM-H6215 整机质量是两件事。当前 CAD 把 DM-H6215 简化为下腿组中的单个实体，未把电机真实定子、转子分别建模；URDF 精细动力学需要另行分配这两部分质量和惯量，不能直接把完整 360 g 都当成轮胎质量。

## joint：每侧九个树关节

下面前缀 s_ 替换为 right_ 或 left_。所有关系均来自现有 SolidWorks 配合，不表示增加新的执行器。

|父 link|子 link|轴心代号|性质|
|---|---|---|---|
|base_link|s_motor_a_input|RA|DM4310 A 主动转动|
|base_link|s_motor_b_input|RB|DM4310 B 主动转动|
|base_link|s_hip_a_crank|O|齿轮耦合输出转动|
|base_link|s_upper_leg|O|齿轮耦合输出转动|
|s_upper_leg|s_rocker|Q|被动转动|
|s_hip_a_crank|s_coupler_29|S|被动转动|
|s_upper_leg|s_lower_leg|K|被动转动|
|s_rocker|s_coupler_35|E|被动转动|
|s_lower_leg|s_wheel|W|DM-H6215 主动轮轴转动|

通常连续转动的电机/轮轴可以使用 continuous；机械限位关节应使用具有经实测确认角度范围的 revolute，不能仅从当前姿态臆定限位。

共 18 个树关节。四个 DM4310 输入和两个轮轴，共六个主动关节，其余是传动输出或被动关节。

## 四个闭环连接，不能直接加成普通 URDF 的树关节

每侧两个闭环：O-S-C-Q-O、Q-E-D-K-Q。保持所有 link 的几何体，仅在 URDF 树拓扑中切断以下连接，不删除 CAD 杆件或配合。

|闭环位置|需要额外连接的两个 link|
|---|---|
|C|s_coupler_29 与 s_rocker|
|D|s_coupler_35 与 s_lower_leg|

左右共四个切口。普通 URDF 表达树结构，需要在目标仿真器内补回闭环约束，或由外部运动学求解器处理被动关节。不能把这些连接全部设为 fixed，也不能为同一子 link 写入两个普通父关节。

## 齿轮耦合

每侧 Input_A -> Output_A、Input_B -> Main_B 均为 27:27 外啮合。统一轴方向后，可用反向 1:1 的 mimic 表示线性角度关系，但 offset 必须依据所选零位标定。mimic 不能替代两处连杆闭环约束；目标软件对 mimic 的支持需核对。

## ref

按截图提示，在 SolidWorks 的 插入 -> 参考几何体 -> 坐标系 中建立参考坐标系，并在特征树中选中后使用 ref+。建议：

- base_ref：整机基准，明确机器人前、左、上方向。
- 每侧 RA、RB、O、Q、S、K、E、W：原点在对应销轴轴线上，关节轴方向统一。O 的两路输出共轴，但属于两个独立 link，不能合并。
- 每侧 C、D 的两端各建一帧，供导出后补闭环约束使用。

推荐 joint 坐标系 Z 轴沿转轴，前提是插件允许明确设置或读取该轴；不能未经核对就把 CAD 全局轴当作 URDF 的关节轴。

## 质量与惯量

现有四个 DM4310 的固定体属于 base，转子属于 Input_A/Input_B。电机实重应在固定和转动部分间合理分配，不能完整重复写到两边。

两台 DM-H6215 已通过下腿组的质量覆盖计入单台 360 g，但这没有校准真实电机的转子/定子质量、重心或惯量。其余部分仍有默认密度。当前质量总计约 2.728 kg 是现有文件的统计值，不能据此认为 URDF 动力学参数已完成校准。

参考：

- ROS URDF 官方仓库关于闭环/树结构限制的讨论：https://github.com/ros/urdf/issues/13
- ros2_control 关节与 mimic 文档：https://control.ros.org/lyrical/doc/ros2_control/hardware_interface/doc/joints_userdoc.html

已补建 ref1–ref27：ref1 是基座坐标系 beasxyz；ref2–ref19 对应 joint1–joint18 的子 link 参考；ref20–ref27 为四个闭环切口两端参考。坐标系在装配体根层按当前姿态数值创建，改变机构姿态后应更新或重建；所属 link 的绑定仍在网页端完成。导出宏询问基座坐标系时填写 beasxyz（本机宏默认名称）。具体编号见 OVO_ref参考坐标系表.csv。
