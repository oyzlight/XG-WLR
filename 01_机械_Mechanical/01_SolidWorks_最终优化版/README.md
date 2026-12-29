# SolidWorks 最终优化版装配体与 STEP 加工包

本目录已通过 SolidWorks 路径收口整理，根目录仅保留 4 项核心内容，所有零件统一存放在 `parts/` 中，无重复文件、无路径丢失。

## 目录结构

```text
01_SolidWorks_最终优化版/
├── Robot_WLR_Final.SLDASM      # 唯一最终整机总装（31 个实例，27 个零件全部指向 parts/，可动配合完整）
├── parts/                      # 全部 27 个 SolidWorks 零件（.SLDPRT）及自定义材料库（.sldmat）
├── STEP_加工零件包/             # 全部新增/修改加工件 STEP（含绿色玻纤套、ABS 固定块、磁铁槽上板、沉头侧板）
└── README.md                   # 本说明文件
```

> **打开方式**：下载整个 `01_SolidWorks_最终优化版/` 文件夹后，直接用 SolidWorks（2025 及以上）双击打开 `Robot_WLR_Final.SLDASM` 即可自动加载 `parts/` 下的全部 27 个零件（已包含 2× 绿色 G10 双轴内支撑套、4× 黑色 ABS 前板固定块与纯平磁铁槽上板）。

---

## STEP 加工零件清单（`STEP_加工零件包/`，共 7 个文件）

| 文件名 | 零件说明 | 推荐材质 / 工艺 | 数量 |
| :--- | :--- | :--- | :---: |
| [`Center48_Inner_Support_G10_v2.STEP`](STEP_加工零件包/Center48_Inner_Support_G10_v2.STEP) | **双轴机内支撑套（绿色）**：OD 28 / ID 11.85 / 长 20 mm，端面 3×M3 攻丝底孔 + 底部 M3 顶丝孔 | FR4 / G10 玻璃纤维 CNC | 2 |
| [`Screen_Clamp_Block_ABS_v2.STEP`](STEP_加工零件包/Screen_Clamp_Block_ABS_v2.STEP) | **前板固定压块（单件）**：33×10×9.6 mm，3.4 mm 腰槽 + 沉头避让，0 干涉夹紧前面板 | 黑色 ABS（CNC / 打印） | 4 |
| [`Screen_Clamp_Block_ABS_v2_4pcs.STEP`](STEP_加工零件包/Screen_Clamp_Block_ABS_v2_4pcs.STEP) | **前板固定压块（4 件拼版）**：可直接发单件打印/加工 | 黑色 ABS | 1 组 |
| [`Upper_Panel_Al6061_v2.STEP`](STEP_加工零件包/Upper_Panel_Al6061_v2.STEP) | **上板（纯平 3.0 mm）**：含中部避让 T 型槽、统一 Ø3.40 M3 孔、后缘双 5.2×3.8 mm 磁铁贯通槽（AB 胶固定） | 6061 铝合金 CNC | 1 |
| [`Lower_Panel_Al6061_v2.STEP`](STEP_加工零件包/Lower_Panel_Al6061_v2.STEP) | **下板（3.0 mm）**：含统一 Ø3.40 M3 压块安装孔 | 6061 铝合金 CNC | 1 |
| [`Plate_side_left_v2.STEP`](STEP_加工零件包/Plate_side_left_v2.STEP) | **左侧板**：新增 PCD Ø20 上 3×M3 90° 沉头孔（与外部 OD36 垫片齐平不干涉） | 6061 铝合金 CNC | 1 |
| [`Plate_side_right_v2.STEP`](STEP_加工零件包/Plate_side_right_v2.STEP) | **右侧板**：新增 PCD Ø20 上 3×M3 90° 沉头孔 | 6061 铝合金 CNC | 1 |

---

## 整机质量与新增紧固件清单

- **整机实测/仿真核对质量**：约 **`3.82 kg`**（含 4×DM-J4310 髋电机、2×DM-H6215 轮毂电机、6S 3500 mAh 电池与全套铝件/连杆）。
- **新增件标准紧固件**：
  - 绿色 G10 双轴支撑套（左右共 2 套）：`M3×12` 90° 沉头内六角螺丝 × 6 + `M3×6` 机米顶丝 × 2
  - 黑色 ABS 前板压块（上下共 4 个）：`M3×10` 半圆头内六角螺丝 × 4 + `M3` 防松螺母 × 4
  - 上板后缘双磁铁槽：`5×3.8×5.2 mm` 强磁铁 × 2（AB 胶粘接固定）
