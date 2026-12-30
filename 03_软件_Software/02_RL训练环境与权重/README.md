> [← 返回软件目录](../README.md) · [主页](../../README.md) · [📐 URDF 与 Isaac Lab USD](../../01_机械_Mechanical/02_URDF与USD模型/README.md) · [⚙️ STM32 固件](../01_STM32H723实机固件/README.md)

# 🧠 Isaac Lab 强化学习训练环境、导出脚本与黄金权重

本目录收纳自研的**串联闭链六连杆轮腿四模式强化学习（RL）任务环境**、课程训练脚本、**PyTorch → ONNX / STM32H723 C99 一键导出脚本**以及经实机验证的黄金策略权重，基于 **Isaac Lab + `robot_lab v2.3.2` + `rsl_rl`** 构建。

---

## 📂 目录结构

```text
02_RL训练环境与权重/
├── isaac_lab_task/
│   └── closed_chain_balance/           # 全部 18 个自研闭链六连杆 Direct RL 任务与运动学/对称性/课程模块
│       ├── __init__.py                 # Gym 任务注册（FourMode-Skills / FourMode-Normal 等）
│       ├── four_mode_skills.py         # 四模式统一环境（NORMAL / RECOVER / JUMP / STAIRS）
│       ├── four_mode_env.py            # 平地平衡与全行程变腿高环境
│       ├── four_mode_policy.py         # 186 维多模式条件策略网络定义
│       ├── sixbar_kinematics.py        # 闭链六连杆解析正运动学与工作空间约束
│       ├── skill_curriculum.py         # 分阶段门控课程学习定义
│       └── ...                         # balance_env / symmetry / support_height / torque_mapping 等
├── scripts/
│   ├── train_wlr_four_mode_curriculum.py   # 四模式门控课程 PPO 训练主入口
│   ├── train_jump_stairs_sim2sim_adr.py    # 跳跃 / 上下台阶 Sim2Sim ADR 强化微调脚本
│   └── export_sim2sim_and_stm32h723.py     # PyTorch Checkpoint → ONNX & STM32H723 纯 C99 一键导出
├── weights/
│   ├── wlr_four_mode_policy_GOLDEN_StageD8.pt    # 最终实机主网 PyTorch 训练权重（rsl_rl Checkpoint，614 KB，可直接续训/仿真回放）
│   └── wlr_four_mode_policy_GOLDEN_StageD8.onnx  # 最终实机主网黄金权重（STM32Cube.AI FP32 ONNX，349 KB）
└── README.md                           # 本说明文档
```

---

## 🧩 接入 `robot_lab` 环境步骤

为了避免重复上传庞大的上游开源库，本仓库仅保留**你自研的增量模块**。在已有 Isaac Lab + [robot_lab (v2.3.2)](https://github.com/fan-ziqi/robot_lab) 环境中按以下 3 步放入即可运行：

1. **放入闭链 USD 资产**：将本仓库 [`01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/`](../../01_机械_Mechanical/02_URDF与USD模型/USD_IsaacLab/) 内的 3 个文件复制到：
   ```text
   robot_lab/source/robot_lab/data/Robots/ClosedChain6Bar/
   ```
2. **放入自研任务包**：将本目录 `isaac_lab_task/closed_chain_balance/` 整个文件夹复制到：
   ```text
   robot_lab/source/robot_lab/robot_lab/tasks/direct/closed_chain_balance/
   ```
3. **放入训练与导出脚本**：将本目录 `scripts/` 下的 3 个脚本复制到：
   ```text
   robot_lab/scripts/validation/
   ```

### 常用训练与导出命令（在 `robot_lab` 根目录运行）

```bash
# 1. 启动四模式课程学习训练（支持 --stage ground / recover / jump / stairs / all）
python scripts/validation/train_wlr_four_mode_curriculum.py \
    --stage ground --num_envs 128 --iterations 500 --headless

# 2. 训练完成后一键导出 Sim2Sim (ONNX / TorchScript) 与 STM32H723 纯 C99 部署包
python scripts/validation/export_sim2sim_and_stm32h723.py \
    --checkpoint logs/rsl_rl/wlr_four_mode_curriculum/<run>/model_accepted.pt \
    --sim2sim_dir deployment/sim2sim_export \
    --stm32_dir deployment/stm32h723_export
```

> **主要注册 Gym Task ID**（见 [`isaac_lab_task/closed_chain_balance/__init__.py`](isaac_lab_task/closed_chain_balance/__init__.py)）：
> - `RobotLab-WLR-ClosedChain-FourMode-Skills-Direct-v0`（四模式统一技能训练）
> - `RobotLab-WLR-ClosedChain-FourMode-Normal-Direct-v0`（平地平衡与高度跟踪）
> - `RobotLab-WLR-ClosedChain-OHeight-Joint-Direct-v0`（闭链支撑高度联合跟踪）

---

## 🏆 实机部署权重（`weights/`）

| 文件名 | 大小 | 说明与用途 |
| :--- | :---: | :--- |
| [`wlr_four_mode_policy_GOLDEN_StageD8.pt`](weights/wlr_four_mode_policy_GOLDEN_StageD8.pt) | `614 KB` | **最终实机主网 PyTorch 原始权重（`rsl_rl` Checkpoint）**，与下方 ONNX 及实机固件 `fourmoder_data_params.c` 一一对应，可直接用于 Isaac Lab 仿真回放、断点续训或按 V1.2 电机参数微调 |
| [`wlr_four_mode_policy_GOLDEN_StageD8.onnx`](weights/wlr_four_mode_policy_GOLDEN_StageD8.onnx) | `349 KB` | **最终实机主网黄金权重（FP32, Opset 13, 输入 `[1, 186]` → 输出 `[1, 6]`）**，已去除动态算子，直接对应 `WLR_Code.ioc` 中的 STM32Cube.AI 导入模型，也可用于 ONNXRuntime Sim2Sim 仿真验证 |
