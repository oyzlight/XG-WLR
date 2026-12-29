"""Sequential gated lessons for one 186-input Actor. No automatic skill claims."""
import argparse
from datetime import datetime
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("skill_plan", REPO/"source/robot_lab/robot_lab/tasks/direct/closed_chain_balance/skill_curriculum.py")
plan = importlib.util.module_from_spec(spec)
spec.loader.exec_module(plan)
p = argparse.ArgumentParser()
p.add_argument("--stage",choices=(*plan.STAGES,"all"),default="ground")
p.add_argument("--checkpoint")
p.add_argument("--profile_checkpoint",default=None,help="Checkpoint whose policy/runtime metadata describes the selected weights")
p.add_argument("--output_root",default=str(REPO/"logs/rsl_rl/wlr_four_mode_curriculum"))
p.add_argument("--iterations",type=int,default=500)
p.add_argument("--block_iterations",type=int,default=50)
p.add_argument("--num_envs",type=int,default=128)
p.add_argument("--eval_steps",type=int,default=2200)
p.add_argument("--learning_rate",type=float,default=2e-5)
p.add_argument("--actor_scope",choices=("auto","all","conditions","jump_context","jump_height","jump_all","jump_head","stairs_context","stairs_head","recover_context","normal_context","normal_head","standing"),default="auto")
p.add_argument("--skill_noise_multiplier",type=float,default=1.)
p.add_argument('--jump_encoder_velocity',action='store_true',help='High-jump observations use encoder position differences; physical velocities/drives are unchanged')
p.add_argument('--jump_coordinated_actuation',action='store_true',help='Validated landing hip torque ramp and datasheet-limited wheel speed/torque envelope')
p.add_argument('--velocity_iterations',type=int,choices=(0,1,2,3,4),default=None)
p.add_argument("--collect_phase_dataset",default=None,help="Save on-policy phase states for offline imitation; never overrides actions")
p.add_argument("--position_iterations",type=int,default=25)
p.add_argument("--disable_recovery_interp",action="store_true")
p.add_argument("--disable_velocity_limit_repair",action="store_true")
p.add_argument("--seed",type=int,default=42)
p.add_argument("--smoke",action="store_true",help="One update and short evaluation; never accepts or advances a lesson")
p.add_argument("--evaluate_only",action="store_true",help="Evaluate without training, accepting, or advancing a lesson")
p.add_argument('--certify_only',action='store_true',help='Two-seed acceptance check; never performs PPO updates')
p.add_argument('--fixed_normal_eval',action='store_true',help='Use a fixed normal-command regression suite independent of recovery reset RNG')
p.add_argument("--accept_baseline",action="store_true",help="Accept a pretrained lesson only after two evaluation seeds pass")
p.add_argument("--defer_evaluation",action="store_true",help="Skip baseline and block evaluations; evaluate only after all requested PPO iterations finish")
from isaaclab.app import AppLauncher
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
if a.stage=="all" and (a.evaluate_only or a.certify_only):
    p.error("evaluate_only requires a single stage")
if a.num_envs<8 or a.iterations<1 or a.block_iterations<1 or a.eval_steps<1 or not 0<a.learning_rate<=1e-3 or not 1<=a.skill_noise_multiplier<=10:
    p.error("Invalid training limits")
if not 4<=a.position_iterations<=30:p.error("Position iterations must stay within 4..30")
root = Path(a.output_root).resolve()
root.mkdir(parents=True,exist_ok=True)
if a.stage=="all":
    for stage in plan.STAGE_ORDER:
        marker=root/stage/"last_run.json"
        marker.parent.mkdir(parents=True,exist_ok=True)
        marker.write_text(json.dumps(dict(status="launching")),encoding="utf-8")
        command=[sys.executable,str(Path(__file__).resolve()),"--stage",stage,"--output_root",str(root),
                 "--iterations",str(a.iterations),"--block_iterations",str(a.block_iterations),
                 "--num_envs",str(a.num_envs),"--eval_steps",str(a.eval_steps),
                 "--learning_rate",str(a.learning_rate),"--seed",str(a.seed),"--device",a.device]
        command.extend(("--actor_scope",a.actor_scope))
        command.extend(("--skill_noise_multiplier",str(a.skill_noise_multiplier)))
        command.extend(("--position_iterations",str(a.position_iterations)))
        if a.disable_recovery_interp:command.append("--disable_recovery_interp")
        if a.disable_velocity_limit_repair:command.append("--disable_velocity_limit_repair")
        if a.headless: command.append("--headless")
        if a.kit_args: command.extend(("--kit_args",a.kit_args))
        if a.checkpoint and stage=="ground": command.extend(("--checkpoint",a.checkpoint))
        if stage=='recover_standing_hold' and not a.smoke:
            command.extend(('--checkpoint',str(REPO/'deployment/four_mode_bootstrap/model_standing_hold_warm.pt'),'--certify_only'))
        if a.smoke: command.append("--smoke")
        if a.accept_baseline: command.append("--accept_baseline")
        if a.defer_evaluation: command.append("--defer_evaluation")
        result = subprocess.run(command,cwd=REPO)
        observed=json.loads(marker.read_text(encoding="utf-8"))
        if result.returncode or a.smoke or observed.get("status")!="passed":
            print("FOUR_MODE_CURRICULUM_PAUSED",stage,observed,flush=True)
            raise SystemExit(result.returncode or 2)
    raise SystemExit(0)

index = plan.STAGE_ORDER.index(a.stage) if a.stage in plan.STAGE_ORDER else -1
if index<0 and not a.checkpoint:p.error('Legacy experiment stages require an explicit --checkpoint')
if a.checkpoint:
    source = Path(a.checkpoint).resolve()
elif index==0:
    source = REPO/"deployment/four_mode_init/model_four_mode_init.pt"
else:
    source = root/plan.STAGE_ORDER[index-1]/"model_accepted.pt"
if not source.is_file():
    p.error(f"Missing checkpoint {source}; complete the preceding lesson first or pass --checkpoint")
marker=root/a.stage/"last_run.json"
marker.parent.mkdir(parents=True,exist_ok=True)
marker.write_text(json.dumps(dict(status="starting",source=str(source))),encoding="utf-8")

app = AppLauncher(a).app
import torch
import gymnasium as gym
import robot_lab.tasks
from isaaclab_tasks.utils import parse_env_cfg, load_cfg_from_registry
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
from rsl_rl.runners import OnPolicyRunner
from robot_lab.tasks.direct.closed_chain_balance.four_mode_policy import SKILL_NORMALIZATION_VERSION,VERSION
from isaaclab.utils.io import dump_yaml
if a.device=="cpu": torch.set_num_threads(1)
task="RobotLab-WLR-ClosedChain-FourMode-Skills-Direct-v0"
source_infos=torch.load(source,map_location='cpu',weights_only=False).get('infos') or {}
profile_source=Path(a.profile_checkpoint).resolve() if a.profile_checkpoint else source
if not profile_source.is_file():
    p.error(f"Missing profile checkpoint {profile_source}")
profile_infos=torch.load(profile_source,map_location='cpu',weights_only=False).get('infos') or {}
source_profile=profile_infos.get('wlr_profile',{})
if a.profile_checkpoint and not source_profile.get('actor_architecture'):
    p.error("--profile_checkpoint must contain infos.wlr_profile.actor_architecture")
if a.actor_scope=='auto':
    if source_profile.get('actor_architecture')=='frozen_recovery_standing_residual_v1':
        a.actor_scope=('jump_context' if a.stage=='jump_small' else 'jump_height') if a.stage.startswith('jump') else ('stairs_context' if a.stage.startswith('stairs') else ('standing' if a.stage.startswith('recover') else ('normal_context' if a.stage=='ground' else 'conditions')))
    else:a.actor_scope='all'
cfg=parse_env_cfg(task,device=a.device,num_envs=a.num_envs)
cfg.curriculum_stage=a.stage
if a.stage == "ground_real_dr" or a.stage.startswith("ground_c"):
    # Match real STM32H723 hardware: 1.0 Nm rated wheel torque, Kd=0.24, 10 ms CAN delay, anti-jitter smoothness
    cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 1.7 if a.stage == "ground_c7_terrain" else (1.6 if a.stage == "ground_c5_height" else (1.4 if a.stage == "ground_c6_speed" else 1.0))
    cfg.robot_cfg.actuators["wheels"].damping = 0.24
    cfg.action_rate_penalty_weight = 0.065 if a.stage == "ground_c7_terrain" else (0.075 if a.stage == "ground_c6_speed" else (0.06 if a.stage == "ground_c4_polish" else (0.05 if a.stage == "ground_c5_height" else 0.035)))
    if a.stage.startswith("ground_c"):
        import os as _os
        cfg.real_action_delay_steps = int(_os.environ.get("WLR_REAL_DELAY_STEPS", "5")) if a.stage in ("ground_c5_height", "ground_c6_speed") else 1
    if a.stage in ("ground_c6_speed", "ground_c7_terrain"):
        import math as _m
        # Golden-based high-speed FWD/REV/YAW + all-terrain rolling stage (50ms lag, 1.7 Nm wheel climb)
        cfg.hip_target_lower = tuple(_m.radians(x) for x in (-19, -28, -19, -28))
        cfg.hip_target_upper = tuple(_m.radians(x) for x in (33, 20, 33, 20))
        h_rng = (0.115, 0.205) if a.stage == "ground_c7_terrain" else (0.155, 0.168)
        cfg.height_stages = (h_rng,)
        cfg.initial_height_stage = 0
        cfg.height_command_range = h_rng
        cfg.height_edge_fraction = 0.15 if a.stage == "ground_c7_terrain" else 0.10
        cfg.height_nominal_fraction = 0.50
        cfg.height_slew_rate_m_s = 0.04
        cfg.yaw_command_range = (-2.4, 2.4)
        cfg.command_resample_s = 3.0
        cfg.motion_acceleration_limits = (1.60, 4.50)
        cfg.task_probabilities = (0.60, 0.20, 0.20, 0.0)
        cfg.leg_difference_limit = 0.0
        cfg.stagger_limit = 0.0
        cfg.height_integral_gain = 0.0
        cfg.height_joint_comp_limit = 0.0
    if a.stage == "ground_c5_height":
        import math as _m
        import os as _os_h
        if _os_h.environ.get("WLR_FULLH_25", "0") == "1":
            # Full-height 0.110..0.250m NORMAL+CH10 head at real 4.20kg + CoM+32mm + 50ms delay:
            # Collision-free [-19,+48]/[-38,+20] hip envelope, safe [-0.60,+0.60] m/s, strong height lock!
            cfg.hip_target_lower = tuple(_m.radians(x) for x in (-19, -38, -19, -38))
            cfg.hip_target_upper = tuple(_m.radians(x) for x in (48, 20, 48, 20))
            _h_min = float(_os_h.environ.get("WLR_MIN_H_M", "0.110"))
            _h_max = float(_os_h.environ.get("WLR_MAX_H_M", "0.250"))
            cfg.height_stages = ((_h_min, _h_max),)
            cfg.height_command_range = (_h_min, _h_max)
            cfg.forward_command_range = (-0.60, 0.60)
            cfg.yaw_command_range = (-1.40, 1.40)
            cfg.task_probabilities = (0.35, 0.45, 0.10, 0.10)
            cfg.max_closure_gap_mm = 3.0
            cfg.stationary_drift_weight = 6.0
            cfg.stationary_speed_weight = 2.0
            cfg.upright_reward_weight = 5.0
            cfg.upright_tracking_sigma = 0.020
            cfg.height_reward_weight = 14.0
            cfg.height_error_penalty_weight = 6.0
            cfg.height_tracking_sigma = 0.0020
            cfg.nominal_hip_reward_weight = 0.0
            cfg.hip_action_margin_penalty_weight = 0.0
            cfg.turn_hip_target_speed_penalty_weight = 0.05
            cfg.turn_height_velocity_penalty_weight = 0.0
            cfg.turn_tilt_rate_penalty_weight = 0.15
            cfg.turn_hip_velocity_penalty_weight = 0.05
            cfg.turn_wheel_target_acc_penalty_weight = 0.05
        elif _os_h.environ.get("WLR_STAIRS_TALL", "0") == "1":
            # Final CoM=+28mm tall-leg (16.0..25.5cm) polish from model_250.pt (already stands at 26cm!):
            # Exact [-19,+48]/[-38,+20] action space + wide height_sigma=0.0025 + linear penalty=4.0 -> never collapses low!
            cfg.hip_target_lower = tuple(_m.radians(x) for x in (-19, -38, -19, -38))
            cfg.hip_target_upper = tuple(_m.radians(x) for x in (48, 20, 48, 20))
            cfg.height_stages = ((0.215, 0.255),)
            cfg.height_command_range = (0.215, 0.255)
            if _os_h.environ.get("WLR_STAIRS_BIDIR", "0") == "1":
                cfg.forward_command_range = (-0.60, 0.60)
                cfg.task_probabilities = (0.35, 0.45, 0.10, 0.10)
                cfg.max_closure_gap_mm = 3.0
                cfg.forward_tracking_sigma = 0.08
                cfg.forward_reward_weight = 5.0
            else:
                cfg.forward_command_range = (-0.50, 0.75)
                cfg.task_probabilities = (0.40, 0.30, 0.20, 0.10)
            cfg.yaw_command_range = (-1.10, 1.10)
            cfg.stationary_drift_weight = 6.0
            cfg.stationary_speed_weight = 2.0
            cfg.upright_reward_weight = 5.0
            cfg.upright_tracking_sigma = 0.020
            cfg.height_reward_weight = 12.0
            cfg.height_error_penalty_weight = 6.0
            cfg.height_tracking_sigma = 0.0020
            cfg.nominal_hip_reward_weight = 0.0
            cfg.hip_action_margin_penalty_weight = 0.0
            cfg.turn_hip_target_speed_penalty_weight = 0.05
            cfg.turn_height_velocity_penalty_weight = 0.0
            cfg.turn_tilt_rate_penalty_weight = 0.15
            cfg.turn_hip_velocity_penalty_weight = 0.05
            cfg.turn_wheel_target_acc_penalty_weight = 0.05
        elif _os_h.environ.get("WLR_LINEAR_TALL", "0") == "1":
            # Keep v4 (+33, -28) hip limits (zero action jump, mechanical max 24.4cm!) + strong upright level body -> smooth linear 0.110..0.235 m
            cfg.hip_target_lower = tuple(_m.radians(x) for x in (-19, -28, -19, -28))
            cfg.hip_target_upper = tuple(_m.radians(x) for x in (33, 20, 33, 20))
            cfg.height_stages = ((0.110, 0.235),)
            cfg.height_command_range = (0.110, 0.235)
            cfg.upright_reward_weight = 4.0
            cfg.upright_tracking_sigma = 0.015
            cfg.height_reward_weight = 8.0
            cfg.height_error_penalty_weight = 1.5
            cfg.height_tracking_sigma = 0.0004
            cfg.nominal_hip_reward_weight = 0.0
            cfg.hip_action_margin_penalty_weight = 0.0
            cfg.turn_hip_target_speed_penalty_weight = 0.05
            cfg.turn_height_velocity_penalty_weight = 0.0
            cfg.turn_tilt_rate_penalty_weight = 0.15
            cfg.turn_hip_velocity_penalty_weight = 0.05
            cfg.turn_wheel_target_acc_penalty_weight = 0.05
        elif _os_h.environ.get("WLR_ULTRA_HEIGHT", "0") == "1":
            # Full collision-free NORMAL hip envelope (Panel 4): h1 in [-19, +48] deg, h2 in [-38, +20] deg -> ground height 0.110..0.255 m!
            cfg.hip_target_lower = tuple(_m.radians(x) for x in (-19, -38, -19, -38))
            cfg.hip_target_upper = tuple(_m.radians(x) for x in (48, 20, 48, 20))
            cfg.height_stages = ((0.110, 0.255),)
            cfg.height_command_range = (0.110, 0.255)
            cfg.height_reward_weight = 10.0
            cfg.height_error_penalty_weight = 2.0
            cfg.height_tracking_sigma = 0.0005
            cfg.nominal_hip_reward_weight = 0.0
            cfg.hip_action_margin_penalty_weight = 0.0
            # Prevent _turn_smoothness_penalty from exploding (-48!) under widened [+48, -38] hip stroke
            cfg.turn_hip_target_speed_penalty_weight = 0.05
            cfg.turn_height_velocity_penalty_weight = 0.0
            cfg.turn_tilt_rate_penalty_weight = 0.10
            cfg.turn_hip_velocity_penalty_weight = 0.05
            cfg.turn_wheel_target_acc_penalty_weight = 0.05
        else:
            # Widened collision-free NORMAL hip envelope: h1 in [-19, +33] deg, h2 in [-28, +20] deg
            # (3 deg safety margin from -22.6/+22.2 deg base-link5 collision; RECOVER keeps original limits on STM32!)
            cfg.hip_target_lower = tuple(_m.radians(x) for x in (-19, -28, -19, -28))
            cfg.hip_target_upper = tuple(_m.radians(x) for x in (33, 20, 33, 20))
            cfg.height_stages = ((0.110, 0.215),)
            cfg.height_command_range = (0.110, 0.215)
        cfg.initial_height_stage = 0
        if _os_h.environ.get("WLR_FULLH_25", "0") == "1":
            cfg.height_edge_fraction = 0.40
            cfg.height_nominal_fraction = 0.15
        elif _os_h.environ.get("WLR_STAIRS_TALL", "0") == "1":
            cfg.height_edge_fraction = 0.50
            cfg.height_nominal_fraction = 0.00
        else:
            cfg.height_edge_fraction = 0.30 if _os_h.environ.get("WLR_ULTRA_HEIGHT", "0") == "1" else 0.25
            cfg.height_nominal_fraction = 0.15
        cfg.height_slew_rate_m_s = 0.08
        _yaw_max = float(_os_h.environ.get("WLR_YAW_MAX", "2.0"))
        if _os_h.environ.get("WLR_STAIRS_TALL", "0") != "1" and _os_h.environ.get("WLR_FULLH_25", "0") != "1":
            cfg.yaw_command_range = (-_yaw_max, _yaw_max)
            cfg.task_probabilities = (0.45, 0.15, 0.40, 0.0)
        cfg.command_resample_s = 4.5
        cfg.motion_acceleration_limits = (1.80, 6.00 if _yaw_max > 2.2 else 4.50)
        cfg.leg_difference_limit = 0.0
        cfg.stagger_limit = 0.0
        # Disable IsaacLab-only Jacobian height compensator so actor.normal_head learns 100% level body directly (matches STM32!)
        cfg.height_integral_gain = 0.0
        cfg.height_joint_comp_limit = 0.0
if a.stage.startswith("jump_") or a.stage.startswith("stairs_") or a.stage.startswith("ramp_"):
    import math as _m
    # Apply the same widened collision-free hip envelope [-19,+33]/[-28,+20] + real-hardware peak wheel (2.0 Nm burst) & delay envelope to JUMP, STAIRS & RAMP!
    cfg.hip_target_lower = tuple(_m.radians(x) for x in (-19, -28, -19, -28))
    cfg.hip_target_upper = tuple(_m.radians(x) for x in (33, 20, 33, 20))
    cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 2.0
    cfg.robot_cfg.actuators["wheels"].damping = 0.24
    cfg.real_action_delay_steps = 1
    import os as _os_c15
    if a.stage == "stairs_1step_15" and _os_c15.environ.get("WLR_CLIMB15_42KG", "0") == "1":
        cfg.hip_target_lower = tuple(_m.radians(x) for x in (-19, -38, -19, -38))
        cfg.hip_target_upper = tuple(_m.radians(x) for x in (48, 20, 48, 20))
        cfg.robot_cfg.actuators["hips"].stiffness = 50.0
        cfg.robot_cfg.actuators["hips"].damping = 2.5
        cfg.robot_cfg.actuators["hips"].effort_limit_sim = 6.0
        cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 2.2
        cfg.robot_cfg.actuators["wheels"].damping = 0.24
        cfg.real_action_delay_steps = 5
        cfg.max_closure_gap_mm = 3.0
        cfg.episode_length_s = 8.0
    if a.stage.startswith("stairs_down"):
        # Downstairs 1-9 steps (15cm tread): 2.0 Nm real hub burst wheel braking + long horizon for 9 steps!
        cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 2.0
        if "rev" in a.stage or "fwd" in a.stage:
            # Exact MuJoCo-verified winning physical damping for 15x15cm 1-9 step descent: Kp=55, Kd=5.0, 6.0 Nm hip!
            cfg.robot_cfg.actuators["hips"].stiffness = 55.0
            cfg.robot_cfg.actuators["hips"].damping = 5.0
            cfg.robot_cfg.actuators["hips"].effort_limit_sim = 6.0
        cfg.max_episode_displacement = 4.5
        cfg.episode_length_s = 12.0
    if a.stage.startswith("obs_fwd_"):
        # Calm-flat + RC-FWD (-vx) no-ramp obstacle curriculum (2.5 -> 4.5 -> 6.5 cm): real-aligned 5.5 Nm hip + 1.8 Nm wheel!
        cfg.robot_cfg.actuators["hips"].stiffness = 50.0
        cfg.robot_cfg.actuators["hips"].damping = 2.8
        cfg.robot_cfg.actuators["hips"].effort_limit_sim = 5.5
        cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 1.8
        cfg.max_episode_displacement = 4.0
        cfg.episode_length_s = 8.0
    if a.stage.startswith("stairs_up_"):
        # Multi-step stair climbing curriculum (5cm -> 8cm -> 12cm -> 15cm): safe 7.0 Nm hip burst + 2.0 Nm wheel!
        cfg.robot_cfg.actuators["hips"].stiffness = 75.0
        cfg.robot_cfg.actuators["hips"].damping = 3.0
        cfg.robot_cfg.actuators["hips"].effort_limit_sim = 7.0
        cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 2.0
        cfg.max_episode_displacement = 4.0
        cfg.episode_length_s = 10.0
    if a.stage.startswith("stairs_1step"):
        import os as _os_sj
        if _os_sj.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1":
            # Real 4.20 kg forward step-jump curriculum (8 -> 12 -> 15 cm):
            # CAD-collision-free MuJoCo/IsaacLab hip range [-25,-40]..[+50,+55] deg
            # (maps via swap_neg to STM32 q1 in [-55,+40] deg, q2 in [-50,+25] deg — identical physical linkage!).
            cfg.hip_target_lower = tuple(_m.radians(x) for x in (-25, -40, -25, -40))
            cfg.hip_target_upper = tuple(_m.radians(x) for x in (50, 55, 50, 55))
            cfg.robot_cfg.actuators["hips"].stiffness = 95.0
            cfg.robot_cfg.actuators["hips"].damping = 2.2
            cfg.robot_cfg.actuators["hips"].effort_limit_sim = 6.8
            cfg.robot_cfg.actuators["hips"].velocity_limit_sim = 20.94
            cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 1.8
            cfg.robot_cfg.actuators["wheels"].damping = 0.24
            cfg.robot_cfg.actuators["wheels"].velocity_limit_sim = 33.51
            cfg.real_action_delay_steps = int(_os_sj.environ.get("WLR_REAL_DELAY_STEPS", "1"))
            cfg.stairs_target_slew_rate = 0.0
            cfg.max_closure_gap_mm = 3.5
            cfg.episode_length_s = 2.2
        else:
            # 15cm 1-step stair climb RL fine-tuning from 18.8cm DAgger checkpoint: match real 7.0 Nm burst & 2.0 Nm wheel!
            cfg.robot_cfg.actuators["hips"].stiffness = 75.0
            cfg.robot_cfg.actuators["hips"].damping = 3.0
            cfg.robot_cfg.actuators["hips"].effort_limit_sim = 7.0
            cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 2.0
            cfg.episode_length_s = 6.0
    if a.stage.startswith("ramp_"):
        # Ramp-jump (飞坡): 2.0 Nm burst wheel for high-speed run-up & air-attitude pitch reaction, 6.0m displacement!
        cfg.robot_cfg.actuators["wheels"].effort_limit_sim = 2.0
        cfg.max_episode_displacement = 6.0
        cfg.episode_length_s = 8.0
    if a.stage in ("jump_12", "jump_15"):
        cfg.jump_hip_burst_nm = 5.5
cfg.jump_encoder_velocity=a.jump_encoder_velocity or source_profile.get('jump_runtime',{}).get('jump_encoder_velocity',False)
cfg.jump_coordinated_actuation=a.jump_coordinated_actuation or source_profile.get('jump_runtime',{}).get('jump_coordinated_actuation',False)
velocity_iterations=a.velocity_iterations if a.velocity_iterations is not None else source_profile.get('velocity_iterations',0)
cfg.sim.physx.min_velocity_iteration_count=velocity_iterations;cfg.sim.physx.max_velocity_iteration_count=velocity_iterations
cfg.robot_cfg.spawn.articulation_props.solver_velocity_iteration_count=velocity_iterations
cfg.seed=a.seed
cfg.recovery_hip_target_interpolation=not a.disable_recovery_interp
cfg.repair_passive_velocity_limits=not a.disable_velocity_limit_repair
recovery_fields=('recovery_target_slew_rate','recovery_target_slew_phase','standing_posture_compensation','standing_latch','posture_tilt_deg','posture_reward_width_deg','posture_height_tolerance','posture_hold_s','posture_angular_limit','posture_speed_limit','posture_height_reward_weight')
for control_key in recovery_fields:
    inherited=source_profile.get('recovery_runtime',{}).get(control_key,source_profile.get(control_key))
    if inherited is not None:setattr(cfg,control_key,inherited)
cfg.sim.physx.min_position_iteration_count=a.position_iterations
cfg.sim.physx.max_position_iteration_count=a.position_iterations
cfg.robot_cfg.spawn.articulation_props.solver_position_iteration_count=a.position_iterations
env=gym.make(task,cfg=cfg).unwrapped
recovery_runtime={key:getattr(cfg,key)for key in recovery_fields}
env.sim._disable_app_control_on_stop_handle=True
exit_code=0


@torch.inference_mode()
def evaluate(policy,steps,seed_offset=10000):
    policy.eval()
    env._jump_reset_count.zero_()
    env.reset(seed=a.seed+seed_offset)
    resample_steps_before=env._command_resample_steps
    fixed_ids=(env._policy_mode==0).nonzero().flatten()
    fixed_commands=None
    if a.fixed_normal_eval:
        env._command_resample_steps=steps*2+1
        speed=env.lesson['speed'];yaw=max(abs(x)for x in cfg.yaw_command_range)
        h=cfg.target_height;d=cfg.leg_difference_limit;s=cfg.stagger_limit
        roles=torch.tensor([[0,0,h,0,0],[speed,0,h,0,0],[-speed,0,h,0,0],[0,yaw,h,0,0],[0,-yaw,h,0,0],
            [0,0,max(cfg.height_command_range[0],h-.003),0,0],[0,0,min(cfg.height_command_range[1],h+.003),0,0],
            [0,0,h,d,0],[0,0,h,-d,0],[0,0,h,0,s],[0,0,h,0,-s]],device=env.device)
        fixed_commands=roles[torch.arange(len(fixed_ids),device=env.device)%len(roles)]
    # Accumulate on-device. Per-mode .item() calls every frame serialize CUDA.
    totals=torch.zeros(4,9,device=env.device,dtype=torch.float64)
    peaks=torch.zeros(4,device=env.device)
    strata=torch.zeros(5,2,device=env.device,dtype=torch.float64)
    first_totals=torch.zeros(4,3,device=env.device,dtype=torch.float64)
    first_strata=torch.zeros_like(strata)
    recovery_pose_totals=torch.zeros(3,2,device=env.device,dtype=torch.float64)
    recovery_pose_first=torch.zeros_like(recovery_pose_totals)
    failures=[]
    jump_events=[];stair_events=[]
    seen=torch.zeros(env.num_envs,device=env.device,dtype=torch.bool)
    phase_observations=[];phase_labels=[];phase_ids=[]
    normal_observations=[];normal_labels=[]
    if a.collect_phase_dataset:
        import copy
        teacher_actor=copy.deepcopy(policy.actor)
        ground=torch.load(REPO/"logs/rsl_rl/wlr_four_mode_curriculum/ground/model_accepted.pt",map_location=env.device,weights_only=False)["model_state_dict"]
        actor_state={key[6:]:value for key,value in ground.items() if key.startswith("actor.")}
        if 'mode_gain' not in actor_state:
            actor_state={'network.'+key:value for key,value in actor_state.items()}
            actor_state['mode_gain']=torch.zeros_like(teacher_actor.mode_gain)
        actor_state.setdefault('mode_down',teacher_actor.mode_down.detach().clone())
        actor_state.setdefault('mode_up',torch.zeros_like(teacher_actor.mode_up))
        teacher_actor.load_state_dict(actor_state)
        teacher_actor.eval()
    for evaluation_step in range(steps):
        if fixed_commands is not None and len(fixed_ids):
            env.set_task_commands(fixed_commands,env_ids=fixed_ids)
            env.commands[fixed_ids,2]=fixed_commands[:,2]
            env._extra_commands[fixed_ids]=fixed_commands[:,3:]
            env._joint_alternating[fixed_ids]=False
        obs=wrapped.get_observations()
        modes=env._policy_mode.clone()
        if a.collect_phase_dataset:
            raw=obs["policy"]
            phase=env._policy_phase
            selected=(modes==1)&((phase==0)|(phase==1))
            if selected.any():
                values=raw[selected].cpu().clone();ids=phase[selected].cpu()
                labels=torch.zeros(len(values),6);labels[:,2]=1.;labels[:,5]=-1.
                labels[ids==1,0]=-.8;labels[ids==1,1]=.8
                labels[ids==1,3]=-.8;labels[ids==1,4]=.8
                phase_observations.append(values);phase_labels.append(labels);phase_ids.append(ids)
            ordinary=modes==0
            if ordinary.any():
                values=raw[ordinary]
                normal_observations.append(values.cpu().clone())
                normal_labels.append(teacher_actor(policy.actor_obs_normalizer(values)).cpu().clone())
        signs=env._recovery_sign.clone()
        axes=env._recovery_axis.clone()
        angles=env._recovery_angle.clone()
        recovery_pose_ids=env._recovery_pose_id.clone()
        lengths_before=env.episode_length_buf.clone()
        phases_before=env._policy_phase.clone()
        jump_targets_before=env._jump_height_target.clone()
        # Score the state/command before stepping, avoiding reset-state pollution.
        _,velocity,angular=env._control_state()
        o_heights=env._o_heights_true()
        errors=torch.stack(((velocity[:,0]-env.commands[:,0]).abs(),
                            (angular[:,2]-env.commands[:,1]).abs(),
                            (env._chassis_height()-env.commands[:,2]).abs(),
                            (o_heights[:,0]-o_heights[:,1]-env._extra_commands[:,0]).abs(),
                            (env._wheel_fore_aft_error()-env._extra_commands[:,1]).abs()),-1)
        settled=env.episode_length_buf>200
        actions=policy.act_inference(obs)
        wrapped.step(actions)
        done=env.reset_terminated | env.reset_time_outs
        for index in (done & env.last_invalid).nonzero().flatten().tolist():
            motor_ids=env._diagnostic_motor_ids
            passive_ids=env._diagnostic_passive_ids
            failures.append(dict(env=index,mode=int(modes[index]),initial_angle=float(angles[index]),
                evaluation_step=evaluation_step+1,episode_step=int(lengths_before[index])+1,
                phase=int(phases_before[index]),gap_mm=float(env.last_step_closure_mm[index]),action=actions[index].tolist(),
                motor_names=[env.robot.joint_names[i] for i in motor_ids],
                motor_velocity_rad_s=env.last_invalid_motor_velocity[index].cpu().tolist(),
                motor_applied_torque_nm=env.last_invalid_motor_torque[index].cpu().tolist(),
                passive_names=[env.robot.joint_names[i] for i in passive_ids],
                passive_velocity_rad_s=env.last_invalid_passive_velocity[index].cpu().tolist(),
                closure_gaps_mm=env.last_invalid_closure_gaps[index].cpu().tolist()))
        first_done=done & ~seen
        pose_groups=(recovery_pose_ids[:,None]==torch.arange(3,device=env.device)[None,:]) & (done & (modes==1))[:,None]
        recovery_pose_totals[:,0]+=pose_groups.sum(0)
        recovery_pose_totals[:,1]+=(pose_groups & env.task_success[:,None]).sum(0)
        first_pose_groups=pose_groups & first_done[:,None]
        recovery_pose_first[:,0]+=first_pose_groups.sum(0)
        recovery_pose_first[:,1]+=(first_pose_groups & env.task_success[:,None]).sum(0)
        for index in (done & (modes==2)).nonzero().flatten().tolist():
            jump_events.append(dict(clearance_m=float(env.last_jump_peak_clearance[index]),
                peak_pitch_deg=float(env.last_jump_peak_pitch[index].rad2deg()),
                backward_pitch_deg=float(env.last_jump_peak_backward_pitch[index].rad2deg()),
                forward_pitch_deg=float(env.last_jump_peak_forward_pitch[index].rad2deg()),
                landing_tilt_deg=float(env.last_task_tilt[index].rad2deg()),
                target_m=float(jump_targets_before[index]),
                success=bool(env.task_success[index]),first_trial=bool(first_done[index]),
                tilt_rad=float(env.last_task_tilt[index]),speed_m_s=float(env.last_task_speed[index]),
                stable_s=float(env.last_jump_level_stable[index]),air_seen=bool(env.last_jump_air_seen[index]),
                launched=bool(env.last_jump_launch_seen[index]),invalid=bool(env.last_invalid[index])))
        for index in (done & (modes==3)).nonzero().flatten().tolist():
            stair_events.append(dict(x_m=float(env.last_stair_x[index]),wheel_levels=env.last_stair_levels[index].tolist(),success=bool(env.task_success[index]),invalid=bool(env.last_invalid[index]),first_trial=bool(first_done[index]),tilt_deg=float(env.last_task_tilt[index].rad2deg())))
        first_totals.index_add_(0,modes,torch.stack((first_done,first_done & env.task_success,first_done & env.last_invalid),-1).double())
        seen |= done
        contribution=torch.cat((done[:,None],(done & env.task_success)[:,None],
                                (done & env.last_invalid)[:,None],
                                torch.nan_to_num(errors,nan=1.,posinf=1.,neginf=1.)*settled[:,None],settled[:,None]),-1).double()
        totals.index_add_(0,modes,contribution)
        peaks.scatter_reduce_(0,modes,env.last_step_closure_mm,reduce="amax",include_self=True)
        groups=torch.stack((signs==1,signs==-1,axes==0,axes==1,angles.abs()>=2.4),-1)
        groups &= (done & (modes==1))[:,None]
        strata[:,0]+=groups.sum(0)
        strata[:,1]+=(groups & env.task_success[:,None]).sum(0)
        first_groups=groups & first_done[:,None]
        first_strata[:,0]+=first_groups.sum(0)
        first_strata[:,1]+=(first_groups & env.task_success[:,None]).sum(0)
        if (evaluation_step+1)%500==0:
            print("FOUR_MODE_EVAL_PROGRESS",seed_offset,evaluation_step+1,
                  "episodes",totals[:,0].long().tolist(),"successes",totals[:,1].long().tolist(),flush=True)
    records={}
    for i,(name,values,peak) in enumerate(zip(plan.MODE_NAMES,totals.cpu().tolist(),peaks.cpu().tolist())):
        episodes,successes,invalid,*rest=values
        samples=rest[-1]
        row=dict(episodes=int(episodes),successes=int(successes),invalid_episodes=int(invalid),
                 closure_peak_mm=peak,samples=int(samples),success_rate=successes/max(1,episodes))
        first_count,first_success,first_invalid=first_totals[i].cpu().tolist()
        row.update(first_episodes=int(first_count),first_successes=int(first_success),
                   first_invalid_episodes=int(first_invalid),first_episode_success_rate=first_success/max(1,first_count))
        for key,value in zip(("speed_mae","yaw_mae","height_mae","difference_mae","stagger_mae"),rest[:-1]):
            row[key]=value/max(1,samples)
        for side,(count,successful) in zip(("positive","negative","pitch","roll","upside_down"),strata.cpu().tolist()):
            if i!=1: count=successful=0
            row[side]=dict(episodes=int(count),successes=int(successful),success_rate=successful/max(1,count))
        for side,(count,successful) in zip(("positive","negative","pitch","roll","upside_down"),first_strata.cpu().tolist()):
            if i!=1: count=successful=0
            row[side].update(first_episodes=int(count),first_successes=int(successful),first_episode_success_rate=successful/max(1,count))
        records[name]=row
    records["recover"]["pose_groups"]={}
    for pose_id,pose_name in enumerate(("front_prone","back_supine","inverted")):
        count,successful=recovery_pose_totals[pose_id].cpu().tolist()
        first_count,first_success=recovery_pose_first[pose_id].cpu().tolist()
        records["recover"]["pose_groups"][pose_name]=dict(
            episodes=int(count),successes=int(successful),success_rate=successful/max(1,count),
            first_episodes=int(first_count),first_successes=int(first_success),
            first_episode_success_rate=first_success/max(1,first_count))
    records["numerical_failures"]=failures
    env._command_resample_steps=resample_steps_before
    records['normal_eval_suite']='fixed_11_role_commands' if a.fixed_normal_eval else 'legacy_random_commands'
    records["jump"].update(target_wheel_clearance_m=env.lesson["jump"],height_events=jump_events)
    successful_jumps=[row for row in jump_events if row["success"]]
    records["jump"]["max_peak_pitch_deg"]=max((row["peak_pitch_deg"] for row in jump_events),default=180.)
    records["jump"]["max_backward_pitch_deg"]=max((row["backward_pitch_deg"] for row in jump_events),default=180.)
    records["jump"]["max_forward_pitch_deg"]=max((row["forward_pitch_deg"] for row in jump_events),default=0.)
    records["jump"]["successful_max_backward_pitch_deg"]=max((row["backward_pitch_deg"] for row in successful_jumps),default=180.)
    records["jump"]["successful_max_forward_pitch_deg"]=max((row["forward_pitch_deg"] for row in successful_jumps),default=0.)
    records["jump"]["successful_max_landing_tilt_deg"]=max((row["landing_tilt_deg"] for row in successful_jumps),default=180.)
    records["jump"]["backward_pitch_failures"]=sum(1 for row in jump_events if row["backward_pitch_deg"]>20.)
    records['jump']['goal_groups']={}
    for target in env.lesson.get('jump_targets',(env.lesson['jump'],)):
        events=[row for row in jump_events if abs(row['target_m']-target)<1e-6]
        first=[row for row in events if row['first_trial']]
        records['jump']['goal_groups'][f'{target:.3f}']=dict(episodes=len(events),successes=sum(row['success']for row in events),success_rate=sum(row['success']for row in events)/max(1,len(events)),first_episodes=len(first),first_episode_success_rate=sum(row['success']for row in first)/max(1,len(first)))
    successful=[row["clearance_m"] for row in jump_events if row["success"] and abs(row['target_m']-env.lesson['jump'])<1e-6]
    records["jump"]["successful_clearance_min_m"]=min(successful) if successful else None
    records["jump"]["successful_clearance_max_m"]=max(successful) if successful else None
    records["stairs"]["target_step_height_m"]=env.lesson["stair"]
    records['stairs']['events']=stair_events
    if a.collect_phase_dataset:
        output=Path(a.collect_phase_dataset);output.parent.mkdir(parents=True,exist_ok=True)
        torch.save(dict(observations=torch.cat(phase_observations),actions=torch.cat(phase_labels),phase=torch.cat(phase_ids),source="student_phase_states_with_expert_primitive_labels"),output)
        torch.save(dict(observations=torch.cat(normal_observations),actions=torch.cat(normal_labels),source="accepted_ground_actor_function_retention"),output.with_suffix(".normal.pt"))
    return records


try:
    agent=load_cfg_from_registry(task,"rsl_rl_cfg_entry_point")
    standing_policy=a.actor_scope in ('standing','normal_head','jump_head','stairs_head') or source_profile.get('actor_architecture')=='frozen_recovery_standing_residual_v1'
    actor_architecture='frozen_recovery_standing_residual_v1' if standing_policy else 'shared_mlp_mode_adapter_v2'
    if standing_policy:
        from robot_lab.tasks.direct.closed_chain_balance.standing_policy import register_standing_policy
        register_standing_policy();agent.policy.class_name='StandingRefinementActorCritic'
    agent.device=env.device
    agent.algorithm.learning_rate=a.learning_rate
    agent.algorithm.entropy_coef=.002
    if (a.actor_scope == 'normal_head' and a.stage != 'ground_c7_terrain') or (a.actor_scope == 'stairs_head' and not a.stage.startswith('obs_fwd_')):
        agent.algorithm.schedule="adaptive"
        agent.algorithm.desired_kl=0.01
    else:
        agent.algorithm.schedule="fixed"
    agent.num_steps_per_env=24
    log=root/a.stage/datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    log.mkdir(parents=True,exist_ok=False)
    wrapped=RslRlVecEnvWrapper(env,clip_actions=None)
    runner=OnPolicyRunner(wrapped,agent.to_dict(),log_dir=str(log),device=env.device)
    runner._prepare_logging_writer()
    infos=runner.load(str(source),load_optimizer=False) or {}
    runner.alg.policy.skill_noise_multiplier=a.skill_noise_multiplier
    runner.alg.policy.skill_noise_mode=2 if a.stage.startswith('jump') else (3 if a.stage.startswith('stairs') else (1 if a.stage.startswith('recover') else -1))
    runner.current_learning_iteration=0
    with torch.no_grad():
        if a.actor_scope == 'normal_head':
            init_ls = -2.4 if a.stage == 'ground_c4_polish' else (-2.0 if a.stage == 'ground_c5_height' else -1.8)
            runner.alg.policy.log_std.fill_(init_ls)
        else:
            runner.alg.policy.log_std.clamp_(min=-3.2,max=-2.3)
    if a.actor_scope=='all':
        for parameter in runner.alg.policy.actor.parameters():parameter.requires_grad_(True)
    elif a.actor_scope=='standing':
        for parameter in runner.alg.policy.actor.parameters():parameter.requires_grad_(False)
        for parameter in runner.alg.policy.actor.standing.parameters():parameter.requires_grad_(True)
        runner.alg.policy.log_std.requires_grad_(False)
    elif a.actor_scope=='normal_head':
        # Train ONLY actor.normal_head (186->64->6) for NORMAL mode; RECOVER/JUMP/STAIRS stay 100% bit-exact!
        for parameter in runner.alg.policy.actor.parameters():parameter.requires_grad_(False)
        for parameter in runner.alg.policy.actor.normal_head.parameters():parameter.requires_grad_(True)
        runner.alg.policy.actor.normal_head_enabled.fill_(True)
        import os as _os_nstd
        _init_nstd = float(_os_nstd.environ.get("WLR_INIT_STD", "0.0"))
        if _init_nstd > 0.0:
            if hasattr(runner.alg.policy, 'log_std'): runner.alg.policy.log_std.data.fill_(math.log(_init_nstd))
            elif hasattr(runner.alg.policy, 'std'): runner.alg.policy.std.data.fill_(_init_nstd)
        runner.alg.policy.log_std.requires_grad_(True)
    elif a.actor_scope=='jump_head':
        # Train ONLY dedicated 186->64->6 residual actor.jump_head on top of working 14cm actor.base (zero-init output -> bit-exact 14cm jump at iter 0!);
        # NORMAL, RECOVER, and STAIRS remain 100% bit-exact frozen!
        for parameter in runner.alg.policy.actor.parameters():parameter.requires_grad_(False)
        if not bool(runner.alg.policy.actor.jump_head_enabled):
            torch.nn.init.zeros_(runner.alg.policy.actor.jump_head[-1].weight)
            torch.nn.init.zeros_(runner.alg.policy.actor.jump_head[-1].bias)
            runner.alg.policy.actor.jump_head_enabled.fill_(True)
            if hasattr(runner.alg.policy, 'log_std'): runner.alg.policy.log_std.data.fill_(-1.2)
            elif hasattr(runner.alg.policy, 'std'): runner.alg.policy.std.data.fill_(0.30)
        for parameter in runner.alg.policy.actor.jump_head.parameters():parameter.requires_grad_(True)
        if hasattr(runner.alg.policy, 'log_std'): runner.alg.policy.log_std.requires_grad_(True)
        elif hasattr(runner.alg.policy, 'std'): runner.alg.policy.std.requires_grad_(True)
    elif a.actor_scope=='stairs_head':
        # Train ONLY dedicated 186->64->6 actor.stairs_head for STAIRS mode (warm-started from real-CoM normal_head if uninitialized);
        # NORMAL, RECOVER, and JUMP remain 100% bit-exact frozen!
        for parameter in runner.alg.policy.actor.parameters():parameter.requires_grad_(False)
        import os as _os_wsj
        if _os_wsj.environ.get("WLR_WARMSTART_FROM_JUMP", "0") == "1":
            # Copy standalone 20cm forward-jump actor.jump_head -> actor.stairs_head for instant jump exploration on iter 0!
            runner.alg.policy.actor.stairs_head.load_state_dict(runner.alg.policy.actor.jump_head.state_dict())
            with torch.no_grad():
                runner.alg.policy.actor.stairs_head[0].weight[:, 178].copy_(runner.alg.policy.actor.stairs_head[0].weight[:, 177])
                runner.alg.policy.actor.stairs_head[0].bias.add_(runner.alg.policy.actor.stairs_head[0].weight[:, 185])
                runner.alg.policy.actor.stairs_head[0].weight[:, 185].zero_()
            runner.alg.policy.actor.stairs_head_enabled.fill_(True)
            print("[WARMSTART] Copied actor.jump_head -> actor.stairs_head (col 178<-177, bias+=col185)", flush=True)
        elif not bool(runner.alg.policy.actor.stairs_head_enabled):
            runner.alg.policy.actor.stairs_head.load_state_dict(runner.alg.policy.actor.normal_head.state_dict())
            # Align mode one-hot column 178 (STAIRS) with warm-started column 175 (NORMAL) for zero-shock iter-0 balance!
            with torch.no_grad():
                runner.alg.policy.actor.stairs_head[0].weight[:, 178].copy_(runner.alg.policy.actor.stairs_head[0].weight[:, 175])
            runner.alg.policy.actor.stairs_head_enabled.fill_(True)
        if a.stage.startswith(("stairs_down", "stairs_up_", "ramp_", "stairs_1step", "obs_fwd_")):
            # Reset exploration floor on each curriculum stage so PPO never stalls at std=0.10
            import os as _os_std
            if _os_std.environ.get("WLR_CLIMB15_42KG", "0") == "1":
                init_std = 0.20
            elif _os_std.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1":
                init_std = float(_os_std.environ.get("WLR_INIT_STD", "0.22" if "08" in a.stage else ("0.20" if "12" in a.stage else "0.18")))
            else:
                init_std = 0.18 if a.stage.startswith("obs_fwd_") else (0.35 if ("08" in a.stage or "03" in a.stage or a.stage.startswith("ramp_")) else 0.28)
            if hasattr(runner.alg.policy, 'log_std'): runner.alg.policy.log_std.data.fill_(math.log(init_std))
            elif hasattr(runner.alg.policy, 'std'): runner.alg.policy.std.data.fill_(init_std)
        elif not bool(runner.alg.policy.actor.stairs_head_enabled):
            if hasattr(runner.alg.policy, 'log_std'): runner.alg.policy.log_std.data.fill_(-0.223)
            elif hasattr(runner.alg.policy, 'std'): runner.alg.policy.std.data.fill_(0.80)
        for parameter in runner.alg.policy.actor.stairs_head.parameters():parameter.requires_grad_(True)
        if hasattr(runner.alg.policy, 'log_std'): runner.alg.policy.log_std.requires_grad_(True)
        elif hasattr(runner.alg.policy, 'std'): runner.alg.policy.std.requires_grad_(True)
    elif a.actor_scope=='jump_all':
        # Train ALL jump-specific adapters (mode[2] + jump_height + jump_prepare + log_std) for real +21mm CoM & widened limits;
        # NORMAL (normal_head), RECOVER (mode[1], standing), and STAIRS (mode[3]) remain 100% bit-exact frozen!
        for parameter in runner.alg.policy.actor.parameters():parameter.requires_grad_(False)
        controlled=runner.alg.policy.actor.base if standing_policy else runner.alg.policy.actor
        first=controlled[0].weight; first.requires_grad_(True)
        fmask=torch.zeros_like(first); fmask[:,177]=1.
        first.register_hook(lambda gradient:gradient*fmask)
        gain=controlled.mode_gain; gain.requires_grad_(True)
        gmask=torch.zeros_like(gain); gmask[2]=1.
        gain.register_hook(lambda gradient:gradient*gmask)
        down=controlled.mode_down; up=controlled.mode_up
        down.requires_grad_(True); up.requires_grad_(True)
        dmask=torch.zeros_like(down); umask=torch.zeros_like(up)
        dmask[:,16:24]=1.; umask[16:24]=1.
        down.register_hook(lambda gradient:gradient*dmask); up.register_hook(lambda gradient:gradient*umask)
        for p_j in (controlled.jump_height_down, controlled.jump_height_up, controlled.jump_height_gain,
                    controlled.jump_prepare_down, controlled.jump_prepare_up, controlled.jump_prepare_gain):
            p_j.requires_grad_(True)
        if hasattr(runner.alg.policy, 'log_std'): runner.alg.policy.log_std.requires_grad_(True)
        elif hasattr(runner.alg.policy, 'std'): runner.alg.policy.std.requires_grad_(True)
    elif a.actor_scope=='jump_height':
        for parameter in runner.alg.policy.actor.parameters():parameter.requires_grad_(False)
        controlled=runner.alg.policy.actor.base if standing_policy else runner.alg.policy.actor
        slot={'jump_05':0,'jump_08':1,'jump_10':2,'jump_12':3,'jump_15':4}[a.stage]
        down=controlled.jump_height_down;up=controlled.jump_height_up;gain=controlled.jump_height_gain
        for parameter in (down,up,gain):parameter.requires_grad_(True)
        dm=torch.zeros_like(down);um=torch.zeros_like(up);gm=torch.zeros_like(gain)
        dm[:,8*slot:8*(slot+1)]=1;um[8*slot:8*(slot+1)]=1;gm[slot]=1
        down.register_hook(lambda gradient:gradient*dm);up.register_hook(lambda gradient:gradient*um);gain.register_hook(lambda gradient:gradient*gm)
        runner.alg.policy.log_std.requires_grad_(False)
    elif a.actor_scope!="all":
        for parameter in runner.alg.policy.actor.parameters():
            parameter.requires_grad_(False)
        controlled=runner.alg.policy.actor.base if standing_policy else runner.alg.policy.actor
        first=controlled[0].weight
        first.requires_grad_(True)
        mask=torch.zeros_like(first)
        # Keep normal flag and shared heading columns fixed. The remaining
        # task/phase columns are exactly zero in ordinary mode.
        if a.actor_scope=="conditions":mask[:,176:185]=1.
        elif a.actor_scope=="jump_context":mask[:,177]=1. # Height/auxiliary slots are shared across skills; condition them through mode adapters.
        elif a.actor_scope=="recover_context":pass # Shared auxiliary column also serves jump/stairs; freeze it.
        elif a.actor_scope=="normal_context":mask[:,175]=1.
        else:mask[:,178]=1.
        first.register_hook(lambda gradient:gradient*mask)
        gain=controlled.mode_gain
        gain.requires_grad_(True)
        gain_mask=torch.zeros_like(gain)
        if a.actor_scope=='jump_context':gain_mask[2]=1.
        elif a.actor_scope=='stairs_context':gain_mask[3]=1.
        elif a.actor_scope=='normal_context':gain_mask[0]=1.
        elif a.actor_scope!='recover_context':gain_mask[1:]=1.
        gain.register_hook(lambda gradient:gradient*gain_mask)
        down=controlled.mode_down;up=controlled.mode_up
        down.requires_grad_(True);up.requires_grad_(True)
        down_mask=torch.zeros_like(down);up_mask=torch.zeros_like(up)
        modes=(0,) if a.actor_scope=='normal_context' else ((1,) if a.actor_scope=='recover_context' else ((2,) if a.actor_scope=='jump_context' else ((3,) if a.actor_scope=='stairs_context' else (1,2,3))))
        for mode in modes:
            down_mask[:,8*mode:8*(mode+1)]=1.;up_mask[8*mode:8*(mode+1)]=1.
        down.register_hook(lambda gradient:gradient*down_mask);up.register_hook(lambda gradient:gradient*up_mask)
        runner.alg.policy.log_std.requires_grad_(False)
    dump_yaml(str(log/"params/env.yaml"),cfg)
    dump_yaml(str(log/"params/agent.yaml"),agent)
    report=dict(stage=a.stage,source=str(source),status="running",smoke=a.smoke,
                actor_scope=a.actor_scope,skill_normalization=SKILL_NORMALIZATION_VERSION,recovery_reset_protocol=cfg.recovery_reset_protocol,recovery_posture_refine=cfg.recovery_posture_refine,recovery_target_slew_rate=cfg.recovery_target_slew_rate,recovery_target_slew_phase=cfg.recovery_target_slew_phase,standing_posture_compensation=cfg.standing_posture_compensation,grounded_recovery_pitch_deg=cfg.grounded_recovery_pitch_deg,
                  skill_noise_multiplier=a.skill_noise_multiplier,skill_reward_version=cfg.skill_reward_version,
                lesson=env.lesson,blocks=[],collision_audit=env.collision_audit,
                physics_hz=1/cfg.sim.dt,policy_hz=1/env.step_dt,
                position_iterations=cfg.sim.physx.max_position_iteration_count,
                max_closure_mm=cfg.max_closure_gap_mm)
    report["closure_sample_hz"]=1/cfg.sim.dt
    report["recovery_hip_target_interpolation"]=cfg.recovery_hip_target_interpolation
    report["velocity_limit_repair"]=env.velocity_limit_repair
    report["velocity_iterations"]=velocity_iterations
    report['jump_validation']=dict(backward_pitch_limit_deg=20,forward_pitch_unrestricted=True,landing_tilt_limit_deg=5,landing_hold_s=cfg.jump_landing_hold_s,closure_limit_mm=cfg.max_closure_gap_mm)
    report['jump_runtime']=dict(jump_landing_hold_s=cfg.jump_landing_hold_s,jump_coordinated_actuation=cfg.jump_coordinated_actuation,jump_encoder_velocity=cfg.jump_encoder_velocity,jump_standing_start=cfg.jump_standing_start,jump_filter_wheels=cfg.jump_filter_wheels,jump_action_smoothing=cfg.jump_action_smoothing,
                                push_pd=[cfg.jump_push_stiffness,cfg.jump_push_damping],
                                landing_pd=[cfg.jump_landing_stiffness,cfg.jump_landing_damping])
    def save_report():
        (log/"curriculum_report.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
        marker.write_text(json.dumps(dict(status=report["status"],report=str(log/"curriculum_report.json")),indent=2),encoding="utf-8")
    def accept(block, origin):
        profile=dict(task=task,mode_protocol=VERSION,curriculum_stage=a.stage,
                     skill_normalization=SKILL_NORMALIZATION_VERSION,recovery_reset_protocol=cfg.recovery_reset_protocol,recovery_posture_refine=cfg.recovery_posture_refine,recovery_target_slew_rate=cfg.recovery_target_slew_rate,recovery_target_slew_phase=cfg.recovery_target_slew_phase,standing_posture_compensation=cfg.standing_posture_compensation,grounded_recovery_pitch_deg=cfg.grounded_recovery_pitch_deg,
                     recovery_phase_protocol="encoder_imu_wait_fold_handoff_v1",
                     position_iterations=a.position_iterations,velocity_iterations=velocity_iterations,
                     recovery_hip_target_interpolation=cfg.recovery_hip_target_interpolation,
                     passive_velocity_limits_repaired=cfg.repair_passive_velocity_limits,
                     dynamic_skill_hip_target_interpolation=cfg.dynamic_skill_hip_target_interpolation,
                     jump_push_pd=[cfg.jump_push_stiffness,cfg.jump_push_damping],
                       actor_architecture=actor_architecture,recovery_runtime=recovery_runtime,jump_runtime=report['jump_runtime'],
                     speed_limit=env.lesson["speed"],trained_task_modes=[i for i,v in enumerate(env.lesson["probabilities"]) if v])
        accepted=root/a.stage/"model_accepted.pt"
        profile['recovery_runtime']=recovery_runtime
        profile['jump_runtime']=report['jump_runtime']
        profile['trained_task_modes']=sorted(set(profile['trained_task_modes'])|set(source_profile.get('trained_task_modes',[0])))
        accepted_infos={"wlr_profile":profile,"four_mode_curriculum":block}
        if "recovery_bootstrap" in infos:accepted_infos["recovery_bootstrap"]=infos["recovery_bootstrap"]
        if 'standing_fit' in infos:accepted_infos['standing_fit']=infos['standing_fit']
        runner.save(str(accepted.with_suffix(".tmp.pt")),infos=accepted_infos)
        accepted.with_suffix(".tmp.pt").replace(accepted)
        milestone=dict(stage=a.stage,time=datetime.now().isoformat(),origin=origin,
                       iterations=block["iterations"],checkpoint=str(accepted),
                       source=str(source),report=str(log/"curriculum_report.json"),
                       bootstrap=infos.get("recovery_bootstrap"),
                       metrics=block["metrics"],holdout=block["holdout"],
                       physics_hz=1/cfg.sim.dt,policy_hz=1/env.step_dt,
                       position_iterations=cfg.sim.physx.max_position_iteration_count,
                       max_closure_mm=cfg.max_closure_gap_mm)
        milestone["closure_sample_hz"]=1/cfg.sim.dt
        milestone["recovery_hip_target_interpolation"]=cfg.recovery_hip_target_interpolation
        (log/"milestone.json").write_text(json.dumps(milestone,indent=2),encoding="utf-8")
        with (root/"milestones.jsonl").open("a",encoding="utf-8") as stream:
            stream.write(json.dumps(milestone)+"\n")
        report.update(status="passed",accepted_checkpoint=str(accepted))
        save_report()
        print("FOUR_MODE_MILESTONE",json.dumps(milestone),flush=True)
    save_report()
    total=0 if (a.evaluate_only or a.certify_only) else (1 if a.smoke else a.iterations)
    evaluation_steps=min(a.eval_steps,20) if a.smoke else (a.eval_steps if a.stage.startswith(("stairs_down","stairs_up_","stairs_1step","ramp_","obs_fwd_")) else max(2200 if env.lesson["probabilities"][3] else 1000,a.eval_steps))
    deferred=a.defer_evaluation and not a.smoke and not a.evaluate_only
    if deferred:
        baseline=None
        ordinary_baseline=None
        report["baseline"]={"status":"deferred_until_requested_iterations_complete"}
        save_report()
    else:
        baseline=evaluate(runner.alg.policy,evaluation_steps)
        report["baseline"]=baseline
        save_report()
        ordinary_baseline=baseline["normal"]["success_rate"]
    completed=0
    if (a.accept_baseline or a.certify_only) and not deferred and not a.smoke and not a.evaluate_only and plan.passed(baseline,a.stage):
        holdout=evaluate(runner.alg.policy,evaluation_steps,20000)
        report["baseline_holdout"]=holdout
        save_report()
        if plan.passed(holdout,a.stage):
            block=dict(iterations=0,metrics=baseline,holdout=holdout,passed=True)
            report["blocks"].append(block)
            accept(block,"pretrained_two_seed_validation")
    while completed<total and report["status"]!="passed":
        amount=min(a.block_iterations,total-completed)
        env.reset(seed=a.seed+completed)
        runner.learn(num_learning_iterations=amount,init_at_random_ep_len=False)
        runner.current_learning_iteration+=1
        completed+=amount
        if deferred:
            profile=dict(task=task,mode_protocol=VERSION,curriculum_stage=a.stage,
                         skill_normalization=SKILL_NORMALIZATION_VERSION,recovery_reset_protocol=cfg.recovery_reset_protocol,recovery_posture_refine=cfg.recovery_posture_refine,recovery_target_slew_rate=cfg.recovery_target_slew_rate,recovery_target_slew_phase=cfg.recovery_target_slew_phase,standing_posture_compensation=cfg.standing_posture_compensation,grounded_recovery_pitch_deg=cfg.grounded_recovery_pitch_deg,
                         position_iterations=a.position_iterations,velocity_iterations=velocity_iterations,
                         recovery_hip_target_interpolation=cfg.recovery_hip_target_interpolation,
                         passive_velocity_limits_repaired=cfg.repair_passive_velocity_limits,
                         dynamic_skill_hip_target_interpolation=cfg.dynamic_skill_hip_target_interpolation,
                         actor_architecture=actor_architecture,recovery_runtime=recovery_runtime,jump_runtime=report['jump_runtime'],
                         speed_limit=env.lesson["speed"],
                         trained_task_modes=infos.get("wlr_profile",{}).get("trained_task_modes",[0]))
            runner.save(str(log/"model_last.pt"),infos={"wlr_profile":profile,"training_progress":{"iterations":completed,"evaluation":"deferred"}})
            report["training_progress"]={"iterations":completed,"evaluation":"deferred"}
            save_report()
            print("FOUR_MODE_TRAINING_PROGRESS",json.dumps(report["training_progress"]),flush=True)
            continue
        metrics=evaluate(runner.alg.policy,evaluation_steps)
        gate=not a.smoke and plan.passed(metrics,a.stage)
        holdout=evaluate(runner.alg.policy,evaluation_steps,20000) if gate else None
        gate=gate and plan.passed(holdout,a.stage)
        profile=dict(task=task,mode_protocol=VERSION,curriculum_stage=a.stage,
                     skill_normalization=SKILL_NORMALIZATION_VERSION,recovery_reset_protocol=cfg.recovery_reset_protocol,recovery_posture_refine=cfg.recovery_posture_refine,recovery_target_slew_rate=cfg.recovery_target_slew_rate,recovery_target_slew_phase=cfg.recovery_target_slew_phase,standing_posture_compensation=cfg.standing_posture_compensation,grounded_recovery_pitch_deg=cfg.grounded_recovery_pitch_deg,
                     position_iterations=a.position_iterations,velocity_iterations=velocity_iterations,
                     recovery_hip_target_interpolation=cfg.recovery_hip_target_interpolation,
                     passive_velocity_limits_repaired=cfg.repair_passive_velocity_limits,
                     dynamic_skill_hip_target_interpolation=cfg.dynamic_skill_hip_target_interpolation,
                     jump_push_pd=[cfg.jump_push_stiffness,cfg.jump_push_damping],
                     actor_architecture=actor_architecture,recovery_runtime=recovery_runtime,jump_runtime=report['jump_runtime'],
                     speed_limit=env.lesson["speed"],trained_task_modes=infos.get("wlr_profile",{}).get("trained_task_modes",[0]))
        block=dict(iterations=completed,metrics=metrics,holdout=holdout,passed=gate)
        report["blocks"].append(block)
        runner.save(str(log/"model_last.pt"),infos={"wlr_profile":profile,"four_mode_curriculum":block})
        if gate:
            accept(block,"trained_two_seed_validation")
            break
        if a.actor_scope=='all' and not a.smoke and ordinary_baseline is not None and ordinary_baseline>=.8 and metrics["normal"]["success_rate"]<ordinary_baseline-.10:
            report["status"]="ordinary_regression_not_accepted"
            save_report()
            exit_code=2
            break
        save_report()
    if deferred and report["status"]=="running":
        print("FOUR_MODE_DEFERRED_FINAL_EVALUATION_START",a.stage,flush=True)
        metrics=evaluate(runner.alg.policy,evaluation_steps)
        holdout=evaluate(runner.alg.policy,evaluation_steps,20000)
        gate=plan.passed(metrics,a.stage) and plan.passed(holdout,a.stage)
        block=dict(iterations=completed,metrics=metrics,holdout=holdout,passed=gate)
        report["blocks"].append(block)
        profile=dict(task=task,mode_protocol=VERSION,curriculum_stage=a.stage,
                     skill_normalization=SKILL_NORMALIZATION_VERSION,recovery_reset_protocol=cfg.recovery_reset_protocol,recovery_posture_refine=cfg.recovery_posture_refine,recovery_target_slew_rate=cfg.recovery_target_slew_rate,recovery_target_slew_phase=cfg.recovery_target_slew_phase,standing_posture_compensation=cfg.standing_posture_compensation,grounded_recovery_pitch_deg=cfg.grounded_recovery_pitch_deg,
                     position_iterations=a.position_iterations,velocity_iterations=velocity_iterations,
                     recovery_hip_target_interpolation=cfg.recovery_hip_target_interpolation,
                     passive_velocity_limits_repaired=cfg.repair_passive_velocity_limits,
                     dynamic_skill_hip_target_interpolation=cfg.dynamic_skill_hip_target_interpolation,
                     actor_architecture=actor_architecture,recovery_runtime=recovery_runtime,jump_runtime=report['jump_runtime'],speed_limit=env.lesson["speed"],
                     trained_task_modes=infos.get("wlr_profile",{}).get("trained_task_modes",[0]))
        runner.save(str(log/"model_last.pt"),infos={"wlr_profile":profile,"four_mode_curriculum":block})
        if gate:
            accept(block,"deferred_final_two_seed_validation")
        else:
            report["status"]="not_mastered_do_not_advance"
            exit_code=2
        print("FOUR_MODE_DEFERRED_FINAL_EVALUATION_RESULT",json.dumps({"status":report["status"],"passed":gate}),flush=True)
    if report["status"]=="running":
        report["status"]="evaluation_only" if a.evaluate_only else ("smoke_only" if a.smoke else "not_mastered_do_not_advance")
        exit_code=0 if a.smoke or a.evaluate_only else 2
    save_report()
    print("FOUR_MODE_LESSON_RESULT",json.dumps(dict(status=report["status"],report=str(log/"curriculum_report.json"))),flush=True)
except Exception:
    import traceback
    traceback.print_exc()
    exit_code=1
finally:
    env.close()
    app.close()
raise SystemExit(exit_code)


