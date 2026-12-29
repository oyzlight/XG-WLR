"""GPU closed-chain wheel-leg standing task with coherent articulation resets."""
from __future__ import annotations

import math
from pathlib import Path

import torch

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg, ViewerCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply, quat_apply_inverse, quat_from_euler_xyz, quat_mul

from .sixbar_kinematics import SixBarLeg
from .support_height import estimate_support_heights
from .skill_curriculum import CLOSURE_LIMIT_MM

ASSET = Path(__file__).resolve().parents[4] / "data/Robots/ClosedChain6Bar/robot_6bar_closed_loop_6dof.usd"
WLR_ASSET = ASSET.with_name("robot_wlr_closed_loop.usd")
WLR_STATIONARY_ASSET = WLR_ASSET.with_name("robot_wlr_stationary_wheel_colliders.usda")
WLR_RANGE_CHECKED_ASSET = WLR_ASSET.with_name("robot_wlr_range_checked.usda")
HIP_NAMES = ("hip_left_1", "hip_left_2", "hip_right_1", "hip_right_2")
WHEEL_NAMES = ("wheel_left", "wheel_right")
ACTION_JOINT_NAMES = (
    "hip_left_1", "hip_left_2", "wheel_left",
    "hip_right_1", "hip_right_2", "wheel_right",
)
HIP_ACTION_COLUMNS = (0, 1, 3, 4)
WHEEL_ACTION_COLUMNS = (2, 5)


@configclass
class ClosedChainBalanceCfg(DirectRLEnvCfg):
    decimation = 5
    episode_length_s = 10.0
    action_space = 6
    observation_space = 25
    state_space = 31
    seed = 42
    action_joint_names: tuple[str, ...] = ACTION_JOINT_NAMES
    closure_paths: tuple[str, ...] = (
        "joints/closure_right_C", "joints/closure_right_D", "joints/closure_left_C", "joints/closure_left_D",
    )
    controller_frame_offset: tuple[float, ...] = (math.sqrt(0.5), -math.sqrt(0.5), 0.0, 0.0)
    chassis_height_offset: float = 0.0

    sim = sim_utils.SimulationCfg(
        dt=0.002,
        # Keep 500 Hz physics and 100 Hz policy updates; render near 60 Hz for GUI playback.
        render_interval=8,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=0.8, dynamic_friction=0.8, restitution=0.0
        ),
        physx=sim_utils.PhysxCfg(
            min_position_iteration_count=64,
            max_position_iteration_count=128,
            min_velocity_iteration_count=8,
            enable_external_forces_every_iteration=True,
        ),
    )
    scene = InteractiveSceneCfg(
        num_envs=16, env_spacing=1.5, replicate_physics=False, clone_in_fabric=False
    )
    robot_cfg = ArticulationCfg(
        prim_path="/World/envs/env_.*/Robot",
        spawn=sim_utils.UsdFileCfg(
            usd_path=str(ASSET),
            activate_contact_sensors=False,
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                fix_root_link=False,
                enabled_self_collisions=True,
                solver_position_iteration_count=128,
                solver_velocity_iteration_count=8,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.1743),
            rot=(math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0),
            joint_pos={
                "hip_.*": 0.2,
                "joint(3|4|12|13)": 0.2,
                "joint(5|6|7|8|14|15|16|17)": 0.0,
                "wheel_.*": 0.0,
            },
            joint_vel={".*": 0.0},
        ),
        actuators={
            "hips": ImplicitActuatorCfg(
                # DM-J4310-2EC V1.1: 3 Nm rated, 7 Nm peak.
                joint_names_expr=["hip_.*"], effort_limit_sim=3.0,
                stiffness=80.0, damping=2.0,
            ),
            "wheels": ImplicitActuatorCfg(
                # DM-H6215: 1 Nm rated, 2 Nm peak. Use rated torque for continuous RL.
                joint_names_expr=["wheel_.*"], effort_limit_sim=1.0,
                stiffness=0.0, damping=0.2,
            ),
        },
    )
    hip_action_scale = 0.10
    hip_action_offset = 0.0
    hip_action_observation_scale = 0.1
    hip_target_lower: tuple[float, ...] | None = None
    hip_target_upper: tuple[float, ...] | None = None
    squash_hip_actions = False
    hip_action_margin_penalty_weight = 0.0
    hip_action_margin_threshold = 0.8
    command_scaled_yaw_sigma = False
    yaw_edge_fraction = 0.0
    turn_velocity_penalty_weight = 0.0
    turn_velocity_penalty_sigma = 0.0004
    turn_velocity_penalty_delay_s = 0.5
    turn_hip_target_speed_penalty_weight = 0.0
    turn_height_velocity_penalty_weight = 0.0
    turn_tilt_rate_penalty_weight = 0.0
    turn_hip_velocity_penalty_weight = 0.0
    turn_wheel_target_acc_penalty_weight = 0.0
    turn_wheel_target_acc_scale = 50.0
    wheel_fore_aft_penalty_weight = 0.0
    wheel_fore_aft_linear_penalty_weight = 0.0
    wheel_fore_aft_tolerance = 0.005
    wheel_fore_aft_scale = 0.02
    wheel_fore_aft_moving_weight = 0.25
    turn_height_velocity_scale = 0.03
    turn_tilt_rate_scale = 0.3
    smoothness_include_stand = False
    smoothness_all_motion = False
    wheel_action_scale = 5.0
    target_height = 0.1713
    height_reward_weight = 0.5
    height_tracking_sigma = 0.001
    height_error_penalty_weight = 0.0
    nominal_hip_reward_weight = 0.5
    stationary_speed_sigma = 0.10
    stationary_drift_weight = 0.5
    stationary_speed_weight = 1.0
    upright_reward_weight = 2.0
    log_heading_error = False
    upright_tracking_sigma = 0.08
    alive_reward = 0.0
    action_rate_penalty_weight = 0.03
    yaw_rate_penalty_weight = 0.0
    heading_penalty_weight = 0.0
    torque_saturation_penalty_weight = 0.0
    max_tilt = 0.45
    max_episode_displacement = 0.8
    max_closure_gap_mm = 0.5
    reset_pitch = 0.04
    viewer = ViewerCfg(eye=(0.35, -0.65, 0.25), lookat=(0.0, 0.0, 0.13))


@configclass
class WlrClosedChainBalanceCfg(ClosedChainBalanceCfg):
    """WLR asset uses Z-up link frames and places the base origin at nominal ground level."""

    action_joint_names: tuple[str, ...] = (
        "link10_joint", "link11_joint", "link18_joint", "link1_joint", "link2_joint", "link9_joint",
    )
    closure_paths: tuple[str, ...] = (
        "link5/RevoluteJoint", "link7/RevoluteJoint", "link14/RevoluteJoint", "link16/RevoluteJoint",
    )
    controller_frame_offset: tuple[float, ...] = (1.0, 0.0, 0.0, 0.0)
    chassis_height_offset: float = 0.171272456646

    def __post_init__(self):
        super().__post_init__()
        self.robot_cfg.spawn.usd_path = str(WLR_ASSET)
        self.robot_cfg.init_state.pos = (0.0, 0.0, 0.003)
        self.robot_cfg.init_state.rot = (1.0, 0.0, 0.0, 0.0)
        self.robot_cfg.init_state.joint_pos = {".*": 0.0}
        self.robot_cfg.actuators["hips"].joint_names_expr = [self.action_joint_names[i] for i in HIP_ACTION_COLUMNS]
        self.robot_cfg.actuators["wheels"].joint_names_expr = [self.action_joint_names[i] for i in WHEEL_ACTION_COLUMNS]


@configclass
class WlrClosedChainStationaryBalanceCfg(WlrClosedChainBalanceCfg):
    """Fine-tune the WLR to hold its initial floor position."""

    decimation = 5
    # Both supplied motor tables specify 120 rpm at the output shaft.
    wheel_action_scale = 120.0 * 2.0 * math.pi / 60.0
    stationary_speed_sigma = 0.005
    stationary_drift_weight = 6.0
    stationary_speed_weight = 1.0
    upright_reward_weight = 4.0
    upright_tracking_sigma = 0.04
    alive_reward = 1.0
    action_rate_penalty_weight = 0.015
    yaw_rate_penalty_weight = 0.1
    heading_penalty_weight = 2.0
    torque_saturation_penalty_weight = 0.01
    max_closure_gap_mm = CLOSURE_LIMIT_MM

    def __post_init__(self):
        super().__post_init__()
        self.robot_cfg.spawn.usd_path = str(WLR_STATIONARY_ASSET)
        self.sim.dt = 0.002
        self.sim.render_interval = 10
        self.sim.physx.min_position_iteration_count = 25
        self.sim.physx.max_position_iteration_count = 25
        self.sim.physx.min_velocity_iteration_count = 0
        self.robot_cfg.spawn.articulation_props.solver_position_iteration_count = 25
        self.robot_cfg.spawn.articulation_props.solver_velocity_iteration_count = 0
        self.robot_cfg.actuators["hips"].stiffness = 50.0
        # Use the continuous rated operating point for balance training.
        self.robot_cfg.actuators["hips"].velocity_limit_sim = self.wheel_action_scale
        self.robot_cfg.actuators["wheels"].velocity_limit_sim = self.wheel_action_scale


@configclass
class WlrClosedChainFlatTrackingCfg(WlrClosedChainBalanceCfg):
    """Level-ground forward speed and chassis height tracking."""

    decimation = 2
    forward_command_range: tuple[float, float] = (-0.18, 0.18)
    height_command_range: tuple[float, float] = (0.163, 0.179)
    height_reward_weight = 1.0
    height_tracking_sigma = 0.0001
    stand_fraction = 0.35
    command_resample_s = 4.0
    max_episode_displacement = 2.4
    forward_tracking_sigma = 0.02
    yaw_tracking_sigma = 0.25
    yaw_tracking_weight = 0.5
    yaw_error_penalty_weight = 0.0
    positive_yaw_error_multiplier = 1.0
    turn_drift_penalty_weight = 0.0
    turn_speed_reward_weight = 0.0
    stand_drift_penalty_weight = 2.0
    forward_tracking_weight = 2.0
    stop_speed_reward_weight = 0.0
    stop_speed_sigma = 0.0004
    yaw_command_range: tuple[float, float] = (0.0, 0.0)
    turn_fraction = 0.0
    command_edge_fraction = 0.0
    height_nominal_fraction = 0.0
    height_edge_fraction = 0.0
    height_slew_rate_m_s = 0.0

    def __post_init__(self):
        super().__post_init__()
        self.sim.dt = 0.005
        self.sim.render_interval = 4
        self.scene.env_spacing = 5.0


@configclass
class WlrClosedChainLowSpeedCfg(WlrClosedChainStationaryBalanceCfg):
    """Introduce straight-line commands while retaining zero-command balance."""

    forward_command_range: tuple[float, float] = (-0.08, 0.08)
    height_command_range: tuple[float, float] = (0.1713, 0.1713)
    stand_fraction = 0.5
    command_resample_s = 4.0
    max_episode_displacement = 2.4
    forward_tracking_sigma = 0.005
    yaw_tracking_sigma = 0.04
    yaw_tracking_weight = 1.0
    yaw_error_penalty_weight = 0.0
    positive_yaw_error_multiplier = 1.0
    turn_drift_penalty_weight = 0.0
    turn_speed_reward_weight = 0.0
    stand_drift_penalty_weight = 6.0
    heading_penalty_weight = 4.0
    yaw_rate_penalty_weight = 0.3
    forward_tracking_weight = 2.0
    stop_speed_reward_weight = 0.0
    stop_speed_sigma = 0.0004
    yaw_command_range: tuple[float, float] = (0.0, 0.0)
    turn_fraction = 0.0
    command_edge_fraction = 0.0
    height_nominal_fraction = 0.0
    height_edge_fraction = 0.0
    height_slew_rate_m_s = 0.0

    def __post_init__(self):
        super().__post_init__()
        self.scene.env_spacing = 5.0


@configclass
class WlrClosedChainTurnCfg(WlrClosedChainLowSpeedCfg):
    """Mix stops, straight driving, and gentle in-place turns."""

    forward_tracking_weight = 2.5
    forward_tracking_sigma = 0.0025
    yaw_tracking_weight = 1.5
    yaw_tracking_sigma = 0.01
    stand_drift_penalty_weight = 8.0
    stop_speed_reward_weight = 1.0
    yaw_command_range: tuple[float, float] = (-0.15, 0.15)
    turn_fraction = 0.4


@configclass
class WlrClosedChainSpeedCurriculumCfg(WlrClosedChainLowSpeedCfg):
    speed_stages: tuple[float, ...] = (0.15, 0.30, 0.50)
    initial_speed_stage = 0
    forward_command_range: tuple[float, float] = (-0.15, 0.15)
    curriculum_window = 64
    curriculum_success_rate = 0.9
    curriculum_direction_min_episodes = 16
    speed_error_penalty_weight = 2.0
    negative_speed_error_multiplier = 1.0
    max_episode_displacement = 6.0
    forward_tracking_weight = 3.0
    forward_tracking_sigma_min = 0.005
    forward_tracking_sigma_fraction = 0.35
    stop_speed_reward_weight = 1.0
    stand_drift_penalty_weight = 8.0

    def __post_init__(self):
        super().__post_init__()
        self.scene.env_spacing = 13.0


@configclass
class WlrClosedChainHipResidualCfg(WlrClosedChainSpeedCurriculumCfg):
    """Use smooth leg corrections around the learned standing target."""

    initial_speed_stage = 1
    hip_action_offset = 0.1
    hip_action_scale = 0.2
    squash_hip_actions = True
    hip_action_margin_penalty_weight = 0.5
    hip_action_margin_threshold = 0.85
    height_reward_weight = 2.0
    height_tracking_sigma = 0.0002
    yaw_tracking_weight = 1.5
    yaw_tracking_sigma = 0.01
    heading_penalty_weight = 6.0
    yaw_rate_penalty_weight = 0.5
    hip_target_lower: tuple[float, ...] = tuple(math.radians(x) for x in (-13, -23, -13, -23))
    hip_target_upper: tuple[float, ...] = tuple(math.radians(x) for x in (33, 18, 33, 18))

    def __post_init__(self):
        super().__post_init__()
        self.robot_cfg.spawn.usd_path = str(WLR_RANGE_CHECKED_ASSET)


@configclass
class WlrClosedChainHipResidualTurnCfg(WlrClosedChainHipResidualCfg):
    """Retain straight-line speed training while introducing gentle turns."""

    initial_speed_stage = 2
    stand_fraction = 0.25
    yaw_command_range: tuple[float, float] = (-0.15, 0.15)
    turn_fraction = 0.4
    command_edge_fraction = 0.25
    negative_speed_error_multiplier = 1.25
    speed_error_penalty_weight = 2.5
    yaw_tracking_weight = 2.0
    yaw_error_penalty_weight = 1.0
    positive_yaw_error_multiplier = 1.5
    turn_drift_penalty_weight = 8.0
    turn_speed_reward_weight = 1.5
    stop_speed_reward_weight = 1.5
    stop_speed_sigma = 0.0001


@configclass
class WlrClosedChainHeightMotionCfg(WlrClosedChainHipResidualTurnCfg):
    """Introduce height variation after turns are accurate and remain in place."""

    # Equal left/right reward weights are required for reflection augmentation.
    positive_yaw_error_multiplier = 1.0
    initial_height_stage = 0
    height_stages: tuple[tuple[float, float], ...] = (
        (0.1713, 0.1713), (0.165, 0.178), (0.160, 0.180),
    )
    height_direction_window = 32
    height_episode_window = 64
    height_success_rate = 0.9
    height_error_tolerance = 0.004
    turn_error_tolerance = 0.04
    turn_translation_tolerance = 0.02
    height_reward_weight = 2.5
    height_error_penalty_weight = 0.5


@configclass
class WlrClosedChainHeightFocusCfg(WlrClosedChainHeightMotionCfg):
    """Consolidate variable-height control before restoring high speeds."""

    speed_stages: tuple[float, ...] = (0.15, 0.30)
    initial_speed_stage = 1
    initial_height_stage = 1
    yaw_command_range: tuple[float, float] = (-0.1, 0.1)
    height_nominal_fraction = 0.5
    height_edge_fraction = 0.3
    height_slew_rate_m_s = 0.01
    height_reward_weight = 3.5
    height_error_penalty_weight = 0.75
    turn_speed_reward_weight = 2.0
    stop_speed_reward_weight = 2.0


@configclass
class WlrClosedChainTurnFocusCfg(WlrClosedChainHipResidualTurnCfg):
    """Refine rotation before increasing the in-place turn rate."""

    speed_stages: tuple[float, ...] = (0.15, 0.30)
    initial_speed_stage = 1
    stand_fraction = 0.2
    turn_fraction = 0.75
    positive_yaw_error_multiplier = 1.0
    yaw_stages: tuple[float, ...] = (0.15, 0.30, 0.50)
    initial_yaw_stage = 2
    yaw_direction_window = 16
    yaw_success_rate = 0.9
    yaw_alignment_tolerance = 0.0
    yaw_edge_fraction = 0.25
    command_scaled_yaw_sigma = True
    yaw_tracking_weight = 5.0
    yaw_error_penalty_weight = 3.0
    turn_speed_reward_weight = 1.0
    turn_drift_penalty_weight = 30.0
    turn_velocity_penalty_weight = 0.5
    upright_reward_weight = 6.0
    height_reward_weight = 3.0
    height_error_penalty_weight = 0.0
    hip_action_margin_penalty_weight = 0.75


@configclass
class WlrClosedChainTurnSmoothCfg(WlrClosedChainTurnFocusCfg):
    """Suppress the turn limit cycle without adding command-filter latency."""

    turn_fraction = 0.625  # 50% turns, 30% straight motion, 20% stops.
    turn_hip_target_speed_penalty_weight = 0.4
    turn_height_velocity_penalty_weight = 0.4
    turn_tilt_rate_penalty_weight = 0.5
    turn_hip_velocity_penalty_weight = 0.1
    turn_wheel_target_acc_penalty_weight = 0.05
    height_error_penalty_weight = 0.25
    wheel_fore_aft_penalty_weight = 0.5


@configclass
class WlrClosedChainAlignmentCfg(WlrClosedChainTurnSmoothCfg):
    """Relearn wheel/leg coordination with aligned axles before height tasks."""

    speed_stages: tuple[float, ...] = (0.15,)
    initial_speed_stage = 0
    initial_yaw_stage = 0
    stand_fraction = 0.4
    turn_fraction = 2.0 / 3.0
    wheel_fore_aft_penalty_weight = 1.5
    wheel_fore_aft_linear_penalty_weight = 0.5
    yaw_alignment_tolerance = 0.005
    height_reward_weight = 5.0
    height_error_penalty_weight = 0.75
    nominal_hip_reward_weight = 2.0


@configclass
class WlrClosedChainHeightPilotCfg(WlrClosedChainAlignmentCfg):
    """Rehearse nominal-height skills while learning a small height interval."""

    speed_stages: tuple[float, ...] = (0.15,)
    initial_speed_stage = 0
    stand_fraction = 0.25
    turn_fraction = 0.6
    yaw_command_range: tuple[float, float] = (-0.30, 0.30)
    initial_yaw_stage = 0
    initial_height_stage = 1
    # Keep this pilot capped until endpoint tracking has been evaluated.
    height_stages: tuple[tuple[float, float], ...] = (
        (0.1713, 0.1713), (0.168, 0.175),
    )
    height_direction_window = 32
    height_episode_window = 64
    height_success_rate = 0.9
    height_error_tolerance = 0.003
    turn_error_tolerance = 0.03
    turn_translation_tolerance = 0.02
    height_nominal_fraction = 0.6
    height_edge_fraction = 0.3
    height_slew_rate_m_s = 0.005
    height_reward_weight = 5.0
    height_error_penalty_weight = 0.75
    nominal_hip_reward_weight = 0.5
    wheel_fore_aft_moving_weight = 0.5
    smoothness_include_stand = True


@configclass
class WlrClosedChainHeightFeedbackCfg(WlrClosedChainHeightPilotCfg):
    """Use encoder/IMU-derived height and axle stagger as policy feedback."""

    observation_space = 28
    state_space = 34
    height_nominal_fraction = 0.4
    height_edge_fraction = 0.6
    sensor_wheel_radius = 0.0400007
    height_tracking_sigma = 0.00005
    height_error_penalty_weight = 1.0


@configclass
class ClosedChainKinematicsCfg(ClosedChainBalanceCfg):
    """Preserve the physical loops and control the planar wheel centers by effort."""

    nominal_hip_stiffness: float = 80.0
    nominal_hip_damping: float = 2.0

    def __post_init__(self):
        super().__post_init__()
        hips = self.robot_cfg.actuators["hips"]
        hips.stiffness = 0.0
        hips.damping = 0.0


class ClosedChainBalanceEnv(DirectRLEnv):
    cfg: ClosedChainBalanceCfg

    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        assert not self.robot.is_fixed_base, "Standing task requires a floating root."
        action_joint_names = cfg.action_joint_names
        self.hip_ids, _ = self.robot.find_joints([action_joint_names[i] for i in HIP_ACTION_COLUMNS], preserve_order=True)
        self.wheel_ids, _ = self.robot.find_joints([action_joint_names[i] for i in WHEEL_ACTION_COLUMNS], preserve_order=True)
        self.motor_ids, _ = self.robot.find_joints(list(action_joint_names), preserve_order=True)
        self.hip_action_columns = torch.tensor(HIP_ACTION_COLUMNS, dtype=torch.long, device=self.device)
        self.wheel_action_columns = torch.tensor(WHEEL_ACTION_COLUMNS, dtype=torch.long, device=self.device)
        self.actions = torch.zeros(self.num_envs, 6, device=self.device)
        if cfg.hip_target_lower is not None:
            self._hip_target_lower = torch.tensor(cfg.hip_target_lower, device=self.device)
            self._hip_target_upper = torch.tensor(cfg.hip_target_upper, device=self.device)
            if self._hip_target_lower.shape != (4,) or self._hip_target_upper.shape != (4,):
                raise ValueError("Hip target bounds must match the four hip action columns.")
            if not (
                (self._hip_target_lower < cfg.hip_action_offset).all()
                and (self._hip_target_upper > cfg.hip_action_offset).all()
            ):
                raise ValueError("The hip target center must lie inside every target interval.")
        self.last_actions = torch.zeros_like(self.actions)
        self._action_delay_buf = torch.zeros(self.num_envs, 8, self.actions.shape[1], device=self.device)
        self._hip_delay_steps = torch.randint(4, 7, (self.num_envs,), device=self.device)
        self.commands = torch.zeros(self.num_envs, 3, device=self.device)
        self.commands[:, 2] = cfg.target_height
        self.origin_xy = torch.zeros(self.num_envs, 2, device=self.device)
        self.initial_heading = torch.zeros(self.num_envs, device=self.device)
        self.frame_offset = torch.tensor(
            cfg.controller_frame_offset, device=self.device
        ).repeat(self.num_envs, 1)
        self._chassis_offset = torch.tensor([0.0, 0.0, cfg.chassis_height_offset], device=self.device).repeat(self.num_envs, 1)
        self.gravity = torch.tensor([0.0, 0.0, -1.0], device=self.device).repeat(self.num_envs, 1)
        self._closure_a = []
        self._closure_b = []
        self._local_a = []
        self._local_b = []
        from pxr import UsdPhysics
        if cfg.wheel_fore_aft_penalty_weight or cfg.wheel_fore_aft_linear_penalty_weight:
            self._wheel_axle_bodies = []
            local = []
            for name in (action_joint_names[i] for i in WHEEL_ACTION_COLUMNS):
                joint = UsdPhysics.Joint(self.scene.stage.GetPrimAtPath(
                    "/World/envs/env_0/Robot/joints/" + name
                ))
                body = joint.GetBody1Rel().GetTargets()[0].name
                self._wheel_axle_bodies.append(self.robot.body_names.index(body))
                local.append(list(joint.GetLocalPos1Attr().Get()))
            self._wheel_axle_local = torch.tensor(local, device=self.device).repeat(self.num_envs, 1, 1)
        for path in cfg.closure_paths:
            prim = self.scene.stage.GetPrimAtPath("/World/envs/env_0/Robot/" + path)
            joint = UsdPhysics.Joint(prim)
            body_a = joint.GetBody0Rel().GetTargets()[0].name
            body_b = joint.GetBody1Rel().GetTargets()[0].name
            self._closure_a.append(self.robot.body_names.index(body_a))
            self._closure_b.append(self.robot.body_names.index(body_b))
            self._local_a.append(list(joint.GetLocalPos0Attr().Get()))
            self._local_b.append(list(joint.GetLocalPos1Attr().Get()))
        self._local_a = torch.tensor(self._local_a, device=self.device).repeat(self.num_envs, 1, 1)
        self._local_b = torch.tensor(self._local_b, device=self.device).repeat(self.num_envs, 1, 1)
        self.max_closure_mm = torch.zeros(self.num_envs, device=self.device)
        self.last_step_closure_mm = torch.zeros(self.num_envs, device=self.device)
        self.last_fallen = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.last_invalid = torch.zeros_like(self.last_fallen)
        self._legs = []
        if isinstance(cfg, ClosedChainKinematicsCfg):
            self._setup_wheel_center_control(cfg)

    def _setup_wheel_center_control(self, cfg):
        nominal_metrics = []
        for side in ("left", "right"):
            leg = SixBarLeg(
                self.scene.stage, "/World/envs/env_0/Robot", side,
                device=self.device, dtype=self.robot.data.joint_pos.dtype,
            )
            output_ids, _ = self.robot.find_joints(list(leg.output_names), preserve_order=True)
            nominal = leg.forward(self.robot.data.default_joint_pos[0, output_ids], jacobian=True)
            # Match the existing joint PD gains to first order around the nominal pose:
            # Jᵀ (J₀⁻ᵀ J₀⁻¹) J is identity at J = J₀.
            inverse = torch.linalg.inv(nominal.wheel_jacobian[:2])
            nominal_metrics.append(inverse.T @ inverse)
            self._legs.append((leg, output_ids))
        self._wheel_metric = torch.stack(nominal_metrics)
        self._hip_effort_limit = cfg.robot_cfg.actuators["hips"].effort_limit_sim
        self._wheel_target_b = torch.zeros(self.num_envs, 2, 3, device=self.device)
        self._wheel_target_valid = torch.zeros(self.num_envs, 2, device=self.device, dtype=torch.bool)
        self.wheel_center_b = torch.zeros_like(self._wheel_target_b)
        self.wheel_velocity_b = torch.zeros_like(self._wheel_target_b)
        self.wheel_control_valid = torch.zeros_like(self._wheel_target_valid)

    def _setup_scene(self):
        self.robot = Articulation(self.cfg.robot_cfg)
        ground_cfg=sim_utils.GroundPlaneCfg(
            usd_path=str(ASSET.with_name('flat_ground.usda')),
            color=None,size=(100.0,100.0),physics_material=self.cfg.sim.physics_material)
        ground_cfg.func('/World/Ground',ground_cfg)
        self.scene.clone_environments(copy_from_source=True)
        # The source USD keeps its world-fixed joint beside the base prim.
        # Isaac Lab's fix_root_link search starts below the base articulation.
        # Disable the sibling joint explicitly for every cloned environment.
        from pxr import UsdPhysics
        for env_path in self.scene.env_prim_paths:
            fixed = self.scene.stage.GetPrimAtPath(env_path + "/Robot/root_joint")
            if fixed:
                UsdPhysics.Joint(fixed).CreateJointEnabledAttr(False)
        self.scene.filter_collisions(global_prim_paths=["/World/Ground"])
        self.scene.articulations["robot"] = self.robot
        light = sim_utils.DomeLightCfg(intensity=450.0)
        light.func("/World/Light", light)

    def _control_state(self):
        # The imported rigid base is Rx(90 degrees); the controller uses Z-up.
        quat = quat_mul(self.robot.data.root_link_quat_w, self.frame_offset)
        projected = quat_apply_inverse(quat, self.gravity)
        linear_w = self.robot.data.root_link_lin_vel_w
        if self.cfg.chassis_height_offset:
            offset_w = quat_apply(quat, self._chassis_offset)
            linear_w = linear_w + torch.cross(self.robot.data.root_link_ang_vel_w, offset_w, dim=-1)
        linear = quat_apply_inverse(quat, linear_w)
        angular = quat_apply_inverse(quat, self.robot.data.root_link_ang_vel_w)
        return projected, linear, angular

    def _chassis_height(self):
        height = self.robot.data.root_link_pos_w[:, 2]
        if self.cfg.chassis_height_offset:
            offset_w = quat_apply(self.robot.data.root_link_quat_w, self._chassis_offset)
            height = height + offset_w[:, 2]
        return height

    def closure_gaps_mm(self):
        data = self.robot.data
        shape = (self.num_envs * 4, 4)
        # Subtract body origins before adding small anchor offsets. Building two
        # float32 world points loses precision for distant cloned environments.
        pa = data.body_link_pos_w[:, self._closure_a].double()
        pb = data.body_link_pos_w[:, self._closure_b].double()
        qa = data.body_link_quat_w[:, self._closure_a].double().reshape(shape)
        qb = data.body_link_quat_w[:, self._closure_b].double().reshape(shape)
        ra = quat_apply(qa, self._local_a.double().reshape(-1, 3)).reshape(self.num_envs, 4, 3)
        rb = quat_apply(qb, self._local_b.double().reshape(-1, 3)).reshape(self.num_envs, 4, 3)
        return (torch.linalg.vector_norm((pa-pb)+ra-rb, dim=-1)*1000.0).to(data.joint_pos.dtype)

    def _pre_physics_step(self, actions):
        self.last_actions.copy_(self.actions)
        self.actions.copy_(actions.clamp(-1.0, 1.0))
        if self.cfg.squash_hip_actions:
            self.actions[:, self.hip_action_columns] = torch.tanh(actions[:, self.hip_action_columns])
        self._action_delay_buf[:, 1:, :] = self._action_delay_buf[:, :-1, :].clone()
        self._action_delay_buf[:, 0, :] = self.actions
        if self._legs:
            nominal = self.robot.data.default_joint_pos[:, self.hip_ids]
            targets = nominal + self.actions[:, self.hip_action_columns] * self.cfg.hip_action_scale
            for i, (leg, _) in enumerate(self._legs):
                target = leg.forward(targets[:, 2 * i:2 * i + 2])
                self._wheel_target_b[:, i] = target.wheel_center_m
                self._wheel_target_valid[:, i] = target.reachable & target.within_closing_limit

    def _apply_wheel_center_control(self):
        efforts = []
        for i, (leg, output_ids) in enumerate(self._legs):
            state = leg.forward(self.robot.data.joint_pos[:, output_ids], jacobian=True)
            qd = self.robot.data.joint_vel[:, output_ids]
            velocity = (state.wheel_jacobian @ qd.unsqueeze(-1)).squeeze(-1)
            error = self._wheel_target_b[:, i, :2] - state.wheel_center_m[:, :2]
            pd = self.cfg.nominal_hip_stiffness * error - self.cfg.nominal_hip_damping * velocity[:, :2]
            force = self._wheel_metric[i] @ pd.unsqueeze(-1)
            torque = (state.wheel_jacobian[:, :2].transpose(-1, -2) @ force).squeeze(-1)
            valid = state.reachable & self._wheel_target_valid[:, i] & torch.isfinite(torque).all(dim=-1)
            efforts.append(torch.where(valid[:, None], torque.clamp(-self._hip_effort_limit, self._hip_effort_limit), 0.0))
            self.wheel_center_b[:, i] = state.wheel_center_m
            self.wheel_velocity_b[:, i] = velocity
            self.wheel_control_valid[:, i] = valid
        self.robot.set_joint_effort_target(torch.cat(efforts, dim=-1), joint_ids=self.hip_ids)

    def _hip_target_offsets(self, actions=None):
        actions = self.actions if actions is None else actions
        hip_actions = actions[:, self.hip_action_columns]
        if self.cfg.hip_target_lower is None:
            return self.cfg.hip_action_offset + hip_actions * self.cfg.hip_action_scale
        center = self.cfg.hip_action_offset
        scale = torch.where(
            hip_actions >= 0, self._hip_target_upper - center, center - self._hip_target_lower
        )
        return center + hip_actions * scale

    def _apply_action(self):
        # Optional real-hardware CAN/actuator delay when enabled by curriculum stage:
        # delay_steps >= 4 uses real-measured asymmetric lag (hips 40~60 ms randomized, wheels 10 ms)
        delay_steps = int(getattr(self.cfg, "real_action_delay_steps", 0))
        if delay_steps >= 4:
            env_idx = torch.arange(self.num_envs, device=self.device)
            hip_act_src = self._action_delay_buf[env_idx, self._hip_delay_steps]
            wheel_act_src = self._action_delay_buf[:, 1]
        elif delay_steps > 0:
            hip_act_src = self.last_actions
            wheel_act_src = self.last_actions
        else:
            hip_act_src = self.actions
            wheel_act_src = self.actions
        wheel_actions = wheel_act_src[:, self.wheel_action_columns]
        if self._legs:
            self._apply_wheel_center_control()
        else:
            self.robot.set_joint_position_target(
                self.robot.data.default_joint_pos[:, self.hip_ids]
                + self._hip_target_offsets(hip_act_src),
                joint_ids=self.hip_ids,
            )
        self.robot.set_joint_velocity_target(
            wheel_actions * self.cfg.wheel_action_scale, joint_ids=self.wheel_ids
        )

    def _get_observations(self):
        gravity, velocity, angular = self._control_state()
        joint_pos = self.robot.data.joint_pos[:, self.hip_ids] - self.robot.data.default_joint_pos[:, self.hip_ids]
        joint_vel = self.robot.data.joint_vel[:, self.motor_ids]
        observed_actions = self.actions
        if self.cfg.hip_action_offset:
            observed_actions = self.actions.clone()
            observed_actions[:, self.hip_action_columns] = self._hip_target_offsets() / self.cfg.hip_action_observation_scale
        obs = torch.cat(
            (angular * 0.25, gravity, self.commands, joint_pos, joint_vel * 0.1, observed_actions), dim=-1
        )
        height = self._chassis_height().unsqueeze(-1)
        drift = self.robot.data.root_link_pos_w[:, :2] - self.origin_xy
        return {"policy": obs, "critic": torch.cat((obs, velocity, height, drift), dim=-1)}

    def _termination_height(self):
        return self._chassis_height()

    def _get_dones(self):
        gravity, _, _ = self._control_state()
        height = self._termination_height()
        fallen = (gravity[:, 2] > -math.cos(self.cfg.max_tilt)) | (height < 0.085)
        drift = self.robot.data.root_link_pos_w[:, :2] - self.origin_xy
        fallen |= torch.linalg.vector_norm(drift, dim=-1) > self.cfg.max_episode_displacement
        closure = self.closure_gaps_mm().amax(dim=-1)
        self.max_closure_mm = torch.maximum(self.max_closure_mm, closure)
        # Numerical failures are terminated and logged independently of falls.
        invalid = (closure > self.cfg.max_closure_gap_mm) | ~torch.isfinite(self.robot.data.root_link_pos_w).all(dim=-1)
        self.last_step_closure_mm.copy_(closure)
        self.last_fallen.copy_(fallen)
        self.last_invalid.copy_(invalid)
        return fallen | invalid, self.episode_length_buf >= self.max_episode_length - 1

    def _get_motion_reward(self, velocity, angular, drift, height_error):
        speed_squared = velocity[:, :2].square().sum(dim=-1)
        drift_squared = drift.square().sum(dim=-1)
        return (
            self.cfg.stationary_speed_weight * torch.exp(-speed_squared / self.cfg.stationary_speed_sigma)
            - self.cfg.stationary_drift_weight * drift_squared
        )

    def _heading_reference(self):
        return self.initial_heading

    def _wheel_axle_centers_w(self):
        quats = self.robot.data.body_link_quat_w[:, self._wheel_axle_bodies]
        return self.robot.data.body_link_pos_w[:, self._wheel_axle_bodies] + quat_apply(
            quats.reshape(-1, 4), self._wheel_axle_local.reshape(-1, 3)
        ).reshape(self.num_envs, 2, 3)

    def _wheel_fore_aft_error(self):
        centers = self._wheel_axle_centers_w()
        controller_quat = quat_mul(self.robot.data.root_link_quat_w, self.frame_offset)
        return quat_apply_inverse(controller_quat, centers[:, 0] - centers[:, 1])[:, 0]

    def _wheel_fore_aft_penalty(self, error=None):
        if not (self.cfg.wheel_fore_aft_penalty_weight or self.cfg.wheel_fore_aft_linear_penalty_weight):
            return torch.zeros(self.num_envs, device=self.device)
        error = self._wheel_fore_aft_error() if error is None else error
        excess = (error.abs() - self.cfg.wheel_fore_aft_tolerance).clamp_min(0.0)
        moving_weight = torch.where(
            self.commands[:, 0] == 0.0, 1.0, self.cfg.wheel_fore_aft_moving_weight
        )
        settled = self.episode_length_buf.remainder(self._command_resample_steps) > (
            self.cfg.turn_velocity_penalty_delay_s / self.step_dt
        )
        self.extras["log"].update({
            "Alignment/wheel_fore_aft_abs_mm": error.abs().mean() * 1000,
            "Alignment/wheel_fore_aft_max_mm": error.abs().max() * 1000,
            "Alignment/wheel_fore_aft_outside_tolerance_fraction": (excess > 0).float().mean(),
        })
        for mode, mask in (
            ("stop", (self.commands[:, 0] == 0) & (self.commands[:, 1] == 0)),
            ("turn", (self.commands[:, 0] == 0) & (self.commands[:, 1] != 0)),
            ("move", self.commands[:, 0] != 0),
        ):
            self.extras["log"][f"Alignment/{mode}_fore_aft_abs_mm"] = (
                (error.abs() * mask).sum() / mask.sum().clamp_min(1) * 1000
            )
        normalized = excess / self.cfg.wheel_fore_aft_scale
        return moving_weight * settled * (
            self.cfg.wheel_fore_aft_penalty_weight * normalized.square()
            + self.cfg.wheel_fore_aft_linear_penalty_weight * normalized
        )

    def _turn_smoothness_penalty(self, velocity, angular):
        weights = (
            self.cfg.turn_hip_target_speed_penalty_weight,
            self.cfg.turn_height_velocity_penalty_weight,
            self.cfg.turn_tilt_rate_penalty_weight,
            self.cfg.turn_hip_velocity_penalty_weight,
            self.cfg.turn_wheel_target_acc_penalty_weight,
        )
        if not any(weights):
            return torch.zeros(self.num_envs, device=self.device)
        settled = self.episode_length_buf.remainder(self._command_resample_steps) > (
            self.cfg.turn_velocity_penalty_delay_s / self.step_dt
        )
        turning = settled & (
            ((self.commands[:, 0] == 0.0) & ((self.commands[:, 1] != 0.0) | self.cfg.smoothness_include_stand))
            | self.cfg.smoothness_all_motion
        )
        # Penalize physical target speed, including the asymmetric angle ranges.
        target_speed = (self._hip_target_offsets() - self._hip_target_offsets(self.last_actions)) / self.step_dt
        hip_cost = weights[0] * target_speed.square().sum(-1)
        height_cost = weights[1] * (velocity[:, 2] / self.cfg.turn_height_velocity_scale).square()
        tilt_cost = weights[2] * (angular[:, :2] / self.cfg.turn_tilt_rate_scale).square().sum(-1)
        hip_velocity = self.robot.data.joint_vel[:, self.hip_ids]
        wheel_target_acc = self.cfg.wheel_action_scale * (
            self.actions[:, self.wheel_action_columns] - self.last_actions[:, self.wheel_action_columns]
        ) / self.step_dt
        actual_hip_cost = weights[3] * hip_velocity.square().sum(-1)
        wheel_cost = weights[4] * (wheel_target_acc / self.cfg.turn_wheel_target_acc_scale).square().sum(-1)
        penalty = hip_cost + height_cost + tilt_cost + actual_hip_cost + wheel_cost
        count = turning.sum().clamp_min(1)
        self.extras["log"].update({
            "Smoothness/turn_hip_target_speed_rms_rad_s": (
                (target_speed.square().mean(-1) * turning).sum() / count
            ).sqrt(),
            "Smoothness/turn_height_speed_rms_m_s": (
                (velocity[:, 2].square() * turning).sum() / count
            ).sqrt(),
            "Smoothness/turn_tilt_rate_rms_rad_s": (
                (angular[:, :2].square().sum(-1) * turning).sum() / count
            ).sqrt(),
            "Smoothness/turn_actual_hip_speed_rms_rad_s": (
                (hip_velocity.square().mean(-1) * turning).sum() / count
            ).sqrt(),
            "Smoothness/turn_wheel_target_acc_rms_rad_s2": (
                (wheel_target_acc.square().mean(-1) * turning).sum() / count
            ).sqrt(),
            "Smoothness/turn_penalty": (penalty * turning).sum() / count,
        })
        return penalty * turning

    def _get_rewards(self):
        gravity, velocity, angular = self._control_state()
        tilt_squared = gravity[:, :2].square().sum(dim=-1)
        height_error = self._chassis_height() - self.commands[:, 2]
        drift = self.robot.data.root_link_pos_w[:, :2] - self.origin_xy
        hip = self.robot.data.joint_pos[:, self.hip_ids] - self.robot.data.default_joint_pos[:, self.hip_ids]
        self.extras["log"] = {
            "Balance/tilt_rad": torch.acos((-gravity[:, 2]).clamp(-1.0, 1.0)).mean(),
            "Balance/closure_peak_mm": self.max_closure_mm.max(),
            "Balance/drift_m": torch.linalg.vector_norm(drift, dim=-1).mean(),
            "Balance/horizontal_speed_m_s": torch.linalg.vector_norm(velocity[:, :2], dim=-1).mean(),
        }
        reward = (
            self.cfg.upright_reward_weight * torch.exp(-tilt_squared / self.cfg.upright_tracking_sigma)
            + self.cfg.alive_reward * (~self.reset_terminated).float()
            + self._get_motion_reward(velocity, angular, drift, height_error)
            + self.cfg.height_reward_weight * torch.exp(-height_error.square() / self.cfg.height_tracking_sigma)
            - self.cfg.height_error_penalty_weight * height_error.abs() / 0.01
            + self.cfg.nominal_hip_reward_weight * torch.exp(-hip.square().sum(dim=-1) / 0.15)
            - 0.02 * self.actions.square().sum(dim=-1)
            - self.cfg.action_rate_penalty_weight * (self.actions - self.last_actions).square().sum(dim=-1)
            - 0.05 * angular.square().sum(dim=-1)
            - self.cfg.yaw_rate_penalty_weight * (angular[:, 2] - self.commands[:, 1]).square()
            - self.cfg.hip_action_margin_penalty_weight * (
                (self.actions[:, self.hip_action_columns].abs() - self.cfg.hip_action_margin_threshold)
                / (1.0 - self.cfg.hip_action_margin_threshold)
            ).clamp_min(0.0).square().sum(dim=-1)
        ) * self.step_dt
        reward -= self._turn_smoothness_penalty(velocity, angular) * self.step_dt
        reward -= self._wheel_fore_aft_penalty() * self.step_dt
        if self.cfg.heading_penalty_weight or self.cfg.log_heading_error:
            heading_delta = self._heading(self.robot.data.root_link_quat_w) - self._heading_reference()
            heading_error = torch.atan2(torch.sin(heading_delta), torch.cos(heading_delta))
            hold_heading = self.commands[:, 1] == 0.0
            reward -= self.cfg.heading_penalty_weight * hold_heading * heading_error.square() * self.step_dt
            self.extras["log"]["Balance/heading_error_deg"] = heading_error.abs().rad2deg().mean()
        if self.cfg.torque_saturation_penalty_weight:
            hip_limit = self.cfg.robot_cfg.actuators["hips"].effort_limit_sim
            wheel_limit = self.cfg.robot_cfg.actuators["wheels"].effort_limit_sim
            hip_fraction = self.robot.data.applied_torque[:, self.hip_ids].abs() / hip_limit
            wheel_fraction = self.robot.data.applied_torque[:, self.wheel_ids].abs() / wheel_limit
            saturation = torch.cat((hip_fraction, wheel_fraction), dim=-1)
            saturation_penalty = (saturation - 0.9).clamp(min=0.0, max=0.1).square().sum(dim=-1)
            reward -= self.cfg.torque_saturation_penalty_weight * saturation_penalty * self.step_dt
            self.extras["log"]["Balance/motor_saturation_fraction"] = (saturation >= 0.9).float().mean()
        if self.cfg.squash_hip_actions:
            self.extras["log"]["Balance/hip_action_near_limit_fraction"] = (
                self.actions[:, self.hip_action_columns].abs() >= 0.95
            ).float().mean()
        reward -= self.reset_terminated.float() * 2.0
        return reward

    def _heading(self, orientation):
        controller_quat = quat_mul(orientation, self.frame_offset[:len(orientation)])
        w, x, y, z = controller_quat.unbind(dim=-1)
        return torch.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y.square() + z.square()))

    @torch.inference_mode()
    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        self.robot.reset(env_ids)
        # Reset every tree DOF to the coherent USD assembly pose. Perturb
        # only the whole root pose, preserving all four loop anchor matches.
        positions = self.robot.data.default_joint_pos[env_ids].clone()
        velocities = torch.zeros_like(positions)
        state = self.robot.data.default_root_state[env_ids].clone()
        state[:, :3] += self.scene.env_origins[env_ids]
        pitch = (torch.rand(len(env_ids), device=self.device) * 2.0 - 1.0) * self.cfg.reset_pitch
        zero = torch.zeros_like(pitch)
        perturbation = quat_from_euler_xyz(zero, pitch, zero)
        orientation = quat_mul(perturbation, state[:, 3:7])
        if self.cfg.chassis_height_offset:
            offset = self._chassis_offset[env_ids]
            state[:, :3] += quat_apply(state[:, 3:7], offset) - quat_apply(orientation, offset)
        state[:, 3:7] = orientation
        self.initial_heading[env_ids] = self._heading(orientation)
        state[:, 7:] = 0.0
        self.robot.write_root_pose_to_sim(state[:, :7], env_ids)
        self.robot.write_root_velocity_to_sim(state[:, 7:], env_ids)
        self.robot.write_joint_state_to_sim(positions, velocities, None, env_ids)
        self.robot.set_joint_position_target(positions, env_ids=env_ids)
        self.robot.set_joint_velocity_target(velocities, env_ids=env_ids)
        if self._legs:
            self.robot.set_joint_effort_target(torch.zeros_like(positions[:, self.hip_ids]), joint_ids=self.hip_ids, env_ids=env_ids)
            self.wheel_center_b[env_ids] = 0.0
            self.wheel_velocity_b[env_ids] = 0.0
            self.wheel_control_valid[env_ids] = False
        self.actions[env_ids] = 0.0
        self.last_actions[env_ids] = 0.0
        self._action_delay_buf[env_ids] = 0.0
        self._hip_delay_steps[env_ids] = torch.randint(4, 7, (len(env_ids),), device=self.device)
        self.origin_xy[env_ids] = state[:, :2]
        self.max_closure_mm[env_ids] = 0.0


class WlrClosedChainFlatTrackingEnv(ClosedChainBalanceEnv):
    cfg: WlrClosedChainFlatTrackingCfg

    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._command_origin_xy = torch.zeros_like(self.origin_xy)
        self._command_heading = torch.zeros_like(self.initial_heading)
        self._height_goal = torch.full_like(self.initial_heading, cfg.target_height)
        self._command_resample_steps = max(1, round(cfg.command_resample_s / self.step_dt))

    @torch.inference_mode()
    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        if self.cfg.height_slew_rate_m_s:
            self.commands[env_ids, 2] = self.cfg.target_height
        self._resample_commands(env_ids, self.origin_xy[env_ids], self.initial_heading[env_ids])

    def _resample_commands(self, env_ids, position_xy, heading):
        low, high = self.cfg.forward_command_range
        forward = torch.empty(len(env_ids), device=self.device).uniform_(low, high)
        if self.cfg.command_edge_fraction:
            edge = torch.rand_like(forward) < self.cfg.command_edge_fraction
            limit = max(abs(low), abs(high))
            magnitude = torch.empty_like(forward).uniform_(0.85 * limit, limit)
            forward = torch.where(edge, magnitude * forward.sign(), forward)
        stand = torch.rand_like(forward) < self.cfg.stand_fraction
        self.commands[env_ids, 0] = forward.masked_fill(stand, 0.0)
        self.commands[env_ids, 1] = 0.0
        if self.cfg.turn_fraction:
            turn = (torch.rand_like(forward) < self.cfg.turn_fraction) & ~stand
            low, high = self.cfg.yaw_command_range
            yaw = torch.empty_like(forward).uniform_(low, high)
            if self.cfg.yaw_edge_fraction:
                edge = torch.rand_like(yaw) < self.cfg.yaw_edge_fraction
                magnitude = torch.empty_like(yaw).uniform_(0.85, 1.0)
                boundary = torch.where(yaw >= 0, high, low)
                yaw = torch.where(edge, magnitude * boundary, yaw)
            self.commands[env_ids, 0] = self.commands[env_ids, 0].masked_fill(turn, 0.0)
            self.commands[env_ids, 1] = yaw.masked_fill(~turn, 0.0)
        low, high = self.cfg.height_command_range
        height = torch.empty_like(forward).uniform_(low, high)
        if self.cfg.height_edge_fraction and high > low:
            edge = torch.rand_like(height) < self.cfg.height_edge_fraction
            upper = torch.rand_like(height) < 0.5
            margin = torch.rand_like(height) * (high - low) * 0.1
            height = torch.where(edge, torch.where(upper, high - margin, low + margin), height)
        if self.cfg.height_nominal_fraction:
            nominal = torch.rand_like(height) < self.cfg.height_nominal_fraction
            height = height.masked_fill(nominal, self.cfg.target_height)
        self._height_goal[env_ids] = height
        if not self.cfg.height_slew_rate_m_s:
            self.commands[env_ids, 2] = height
        self._command_origin_xy[env_ids] = position_xy
        self._command_heading[env_ids] = heading

    def _heading_reference(self):
        return self._command_heading if self.cfg.turn_fraction else self.initial_heading

    def _get_rewards(self):
        reward = super()._get_rewards()
        # Score the command that produced this step before sampling the next one.
        due = (self.episode_length_buf % self._command_resample_steps == 0) & ~self.reset_buf
        env_ids = due.nonzero(as_tuple=True)[0]
        if len(env_ids):
            self._resample_commands(
                env_ids, self.robot.data.root_link_pos_w[env_ids, :2],
                self._heading(self.robot.data.root_link_quat_w[env_ids]),
            )
        if self.cfg.height_slew_rate_m_s:
            step = self.cfg.height_slew_rate_m_s * self.step_dt
            self.commands[:, 2] += (self._height_goal - self.commands[:, 2]).clamp(-step, step)
        return reward

    def _get_motion_reward(self, velocity, angular, drift, height_error):
        forward_error = velocity[:, 0] - self.commands[:, 0]
        yaw_error = angular[:, 2] - self.commands[:, 1]
        yaw_sigma = self.cfg.yaw_tracking_sigma
        if self.cfg.command_scaled_yaw_sigma:
            yaw_sigma = (0.5 * self.commands[:, 1]).square().clamp_min(0.01)
        yaw_scale = torch.sqrt(yaw_sigma) if isinstance(yaw_sigma, torch.Tensor) else math.sqrt(yaw_sigma)
        stand = (self.commands[:, 0] == 0.0) & (self.commands[:, 1] == 0.0)
        turn_in_place = (self.commands[:, 0] == 0.0) & (self.commands[:, 1] != 0.0)
        turn_settled = self.episode_length_buf.remainder(self._command_resample_steps) > (
            self.cfg.turn_velocity_penalty_delay_s / self.step_dt
        )
        yaw_direction_weight = torch.where(
            self.commands[:, 1] > 0.0, self.cfg.positive_yaw_error_multiplier, 1.0
        )
        stand_drift = torch.linalg.vector_norm(self.origin_xy + drift - self._command_origin_xy, dim=-1)
        self.extras["log"].update({
            "Tracking/forward_mae_m_s": forward_error.abs().mean(),
            "Tracking/yaw_mae_rad_s": yaw_error.abs().mean(),
            "Tracking/height_mae_m": height_error.abs().mean(),
            "Tracking/stand_drift_m": (stand_drift * stand).sum() / stand.sum().clamp_min(1),
            "Tracking/closure_failure_fraction": self.last_invalid.float().mean(),
        })
        return (
            self.cfg.forward_tracking_weight * torch.exp(-forward_error.square() / self.cfg.forward_tracking_sigma)
            + 0.25 * torch.exp(-velocity[:, 1].square() / 0.02)
            + self.cfg.yaw_tracking_weight * torch.exp(-yaw_error.square() / yaw_sigma)
            - self.cfg.yaw_error_penalty_weight * yaw_direction_weight * yaw_error.abs() / yaw_scale
            - self.cfg.stand_drift_penalty_weight * stand * stand_drift.square()
            - self.cfg.turn_drift_penalty_weight * turn_in_place * stand_drift.square()
            - self.cfg.turn_velocity_penalty_weight * turn_in_place * turn_settled * (
                velocity[:, :2].square().sum(dim=-1) / self.cfg.turn_velocity_penalty_sigma
            )
            + self.cfg.turn_speed_reward_weight * turn_in_place * torch.exp(
                -velocity[:, :2].square().sum(dim=-1) / self.cfg.stop_speed_sigma
            )
            + self.cfg.stop_speed_reward_weight * stand * torch.exp(
                -velocity[:, :2].square().sum(dim=-1) / self.cfg.stop_speed_sigma
            )
        )


class WlrClosedChainSpeedCurriculumEnv(WlrClosedChainFlatTrackingEnv):
    cfg: WlrClosedChainSpeedCurriculumCfg

    def __init__(self, cfg, render_mode=None, **kwargs):
        if not 0 <= cfg.initial_speed_stage < len(cfg.speed_stages):
            raise ValueError("initial_speed_stage must index speed_stages.")
        limit = cfg.speed_stages[cfg.initial_speed_stage]
        cfg.forward_command_range = (-limit, limit)
        cfg.forward_tracking_sigma = self._speed_tracking_sigma(cfg, limit)
        super().__init__(cfg, render_mode, **kwargs)
        self.speed_stage = cfg.initial_speed_stage
        self._stage_episodes = 0
        self._direction_episodes = [0, 0]
        self._direction_successes = [0, 0]
        self._episode_stage = torch.full_like(self.episode_length_buf, self.speed_stage)
        self._tracking_samples = torch.zeros(self.num_envs, device=self.device)
        self._tracking_errors = torch.zeros(self.num_envs, 3, device=self.device)
        self._direction_samples = torch.zeros(self.num_envs, 2, device=self.device)
        self._direction_errors = torch.zeros_like(self._direction_samples)

    @staticmethod
    def _speed_tracking_sigma(cfg, limit):
        return max(cfg.forward_tracking_sigma_min, (cfg.forward_tracking_sigma_fraction * limit) ** 2)

    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        eligible = (self._tracking_samples[env_ids] >= 100) & (
            self._episode_stage[env_ids] == self.speed_stage
        )
        errors = self._tracking_errors[env_ids] / self._tracking_samples[env_ids, None].clamp_min(1)
        tolerance = max(0.025, self.cfg.speed_stages[self.speed_stage] * 0.15)
        self._stage_episodes += int(eligible.sum())
        for direction in range(2):
            samples = self._direction_samples[env_ids, direction]
            eligible_direction = (samples >= 50) & (self._episode_stage[env_ids] == self.speed_stage)
            error_direction = self._direction_errors[env_ids, direction] / samples.clamp_min(1)
            successful_direction = (
                eligible_direction & self.reset_time_outs[env_ids] & ~self.reset_terminated[env_ids]
                & (error_direction <= tolerance) & (errors[:, 1] <= 0.1) & (errors[:, 2] <= 0.015)
            )
            self._direction_episodes[direction] += int(eligible_direction.sum())
            self._direction_successes[direction] += int(successful_direction.sum())
        if (
            self._stage_episodes >= self.cfg.curriculum_window
            and min(self._direction_episodes) >= self.cfg.curriculum_direction_min_episodes
        ):
            rate = min(
                successes / episodes
                for successes, episodes in zip(self._direction_successes, self._direction_episodes)
            )
            if rate >= self.cfg.curriculum_success_rate and self.speed_stage < len(self.cfg.speed_stages) - 1:
                self.speed_stage += 1
                limit = self.cfg.speed_stages[self.speed_stage]
                self.cfg.forward_command_range = (-limit, limit)
                self.cfg.forward_tracking_sigma = self._speed_tracking_sigma(self.cfg, limit)
            self._stage_episodes = 0
            self._direction_episodes = [0, 0]
            self._direction_successes = [0, 0]
        self._tracking_samples[env_ids] = 0
        self._tracking_errors[env_ids] = 0
        self._direction_samples[env_ids] = 0
        self._direction_errors[env_ids] = 0
        self._episode_stage[env_ids] = self.speed_stage
        super()._reset_idx(env_ids)

    def _get_motion_reward(self, velocity, angular, drift, height_error):
        reward = super()._get_motion_reward(velocity, angular, drift, height_error)
        # Score substantial speed commands after their initial 0.5 s response.
        limit = self.cfg.speed_stages[self.speed_stage]
        settled = self.episode_length_buf.remainder(self._command_resample_steps) > 50
        eligible = settled & (self.commands[:, 0].abs() >= 0.5 * limit)
        errors = torch.stack((
            (velocity[:, 0] - self.commands[:, 0]).abs(),
            angular[:, 2].abs(), height_error.abs(),
        ), dim=-1)
        self._tracking_samples += eligible
        self._tracking_errors += errors * eligible[:, None]
        direction_masks = torch.stack((
            eligible & (self.commands[:, 0] > 0),
            eligible & (self.commands[:, 0] < 0),
        ), dim=-1)
        self._direction_samples += direction_masks
        self._direction_errors += errors[:, :1] * direction_masks
        direction_weight = torch.where(
            self.commands[:, 0] < 0, self.cfg.negative_speed_error_multiplier, 1.0
        )
        reward -= self.cfg.speed_error_penalty_weight * direction_weight * errors[:, 0] / limit
        self.extras["log"]["Curriculum/speed_limit_m_s"] = limit
        self.extras["log"]["Curriculum/stage"] = self.speed_stage
        self.extras["log"]["Tracking/positive_command_mae_m_s"] = (
            errors[:, 0] * (self.commands[:, 0] > 0)
        ).sum() / (self.commands[:, 0] > 0).sum().clamp_min(1)
        self.extras["log"]["Tracking/negative_command_mae_m_s"] = (
            errors[:, 0] * (self.commands[:, 0] < 0)
        ).sum() / (self.commands[:, 0] < 0).sum().clamp_min(1)
        return reward


class WlrClosedChainHeightMotionEnv(WlrClosedChainSpeedCurriculumEnv):
    cfg: WlrClosedChainHeightMotionCfg

    def __init__(self, cfg, render_mode=None, **kwargs):
        if not 0 <= cfg.initial_height_stage < len(cfg.height_stages):
            raise ValueError("initial_height_stage must index height_stages.")
        cfg.height_command_range = cfg.height_stages[cfg.initial_height_stage]
        super().__init__(cfg, render_mode, **kwargs)
        self.height_stage = cfg.initial_height_stage
        self._episode_height_stage = torch.full_like(self.episode_length_buf, self.height_stage)
        self._height_samples = torch.zeros(self.num_envs, device=self.device)
        self._height_errors = torch.zeros_like(self._height_samples)
        self._turn_samples = torch.zeros(self.num_envs, 2, device=self.device)
        self._turn_errors = torch.zeros_like(self._turn_samples)
        self._turn_translation = torch.zeros_like(self._turn_samples)
        self._height_direction_episodes = [0, 0]
        self._height_direction_successes = [0, 0]
        self._height_eligible_episodes = 0
        self._height_successful_episodes = 0

    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        height_error = self._height_errors[env_ids] / self._height_samples[env_ids].clamp_min(1)
        completed = self.reset_time_outs[env_ids] & ~self.reset_terminated[env_ids]
        height_eligible = (self._height_samples[env_ids] >= 200) & (
            self._episode_height_stage[env_ids] == self.height_stage
        )
        self._height_eligible_episodes += int(height_eligible.sum())
        self._height_successful_episodes += int((
            height_eligible & completed & (height_error <= self.cfg.height_error_tolerance)
        ).sum())
        for direction in range(2):
            samples = self._turn_samples[env_ids, direction]
            eligible = (
                (samples >= 100) & (self._height_samples[env_ids] >= 200)
                & (self._episode_height_stage[env_ids] == self.height_stage)
            )
            turn_error = self._turn_errors[env_ids, direction] / samples.clamp_min(1)
            translation = self._turn_translation[env_ids, direction] / samples.clamp_min(1)
            success = (
                eligible & completed & (height_error <= self.cfg.height_error_tolerance)
                & (turn_error <= self.cfg.turn_error_tolerance)
                & (translation <= self.cfg.turn_translation_tolerance)
            )
            self._height_direction_episodes[direction] += int(eligible.sum())
            self._height_direction_successes[direction] += int(success.sum())
        ready = self._height_eligible_episodes >= self.cfg.height_episode_window
        rate = self._height_successful_episodes / max(self._height_eligible_episodes, 1)
        if self.height_stage == 0:
            ready = min(self._height_direction_episodes) >= self.cfg.height_direction_window
            rate = min(
                successes / max(episodes, 1)
                for successes, episodes in zip(self._height_direction_successes, self._height_direction_episodes)
            )
        if ready:
            if rate >= self.cfg.height_success_rate and self.height_stage < len(self.cfg.height_stages) - 1:
                self.height_stage += 1
                self.cfg.height_command_range = self.cfg.height_stages[self.height_stage]
            self._height_direction_episodes = [0, 0]
            self._height_direction_successes = [0, 0]
            self._height_eligible_episodes = 0
            self._height_successful_episodes = 0
        self._height_samples[env_ids] = 0
        self._height_errors[env_ids] = 0
        self._turn_samples[env_ids] = 0
        self._turn_errors[env_ids] = 0
        self._turn_translation[env_ids] = 0
        self._episode_height_stage[env_ids] = self.height_stage
        super()._reset_idx(env_ids)

    def _get_motion_reward(self, velocity, angular, drift, height_error):
        reward = super()._get_motion_reward(velocity, angular, drift, height_error)
        settled = self.episode_length_buf.remainder(self._command_resample_steps) > 50
        varied = torch.ones_like(settled)
        if self.height_stage > 0 and self.cfg.height_nominal_fraction:
            varied = (self._height_goal - self.cfg.target_height).abs() >= 0.001
        height_samples = settled & varied
        self._height_samples += height_samples
        self._height_errors += height_error.abs() * height_samples
        limit = max(abs(x) for x in self.cfg.yaw_command_range)
        turning = settled & (self.commands[:, 0] == 0.0) & (self.commands[:, 1].abs() >= 0.5 * limit)
        masks = torch.stack((
            turning & (self.commands[:, 1] > 0), turning & (self.commands[:, 1] < 0),
        ), dim=-1)
        self._turn_samples += masks
        self._turn_errors += (angular[:, 2] - self.commands[:, 1]).abs()[:, None] * masks
        self._turn_translation += velocity[:, :2].norm(dim=-1)[:, None] * masks
        goal_error = (height_error + self.commands[:, 2] - self._height_goal).abs()
        low_goal = self._height_goal < self.cfg.target_height - 0.001
        high_goal = self._height_goal > self.cfg.target_height + 0.001
        self.extras["log"].update({
            "Curriculum/height_stage": self.height_stage,
            "Curriculum/height_min_m": self.cfg.height_command_range[0],
            "Curriculum/height_max_m": self.cfg.height_command_range[1],
            "Curriculum/height_episode_success_rate": (
                self._height_successful_episodes / max(self._height_eligible_episodes, 1)
            ),
            "Tracking/height_goal_mae_m": goal_error.mean(),
            "Tracking/low_height_goal_mae_m": (goal_error * low_goal).sum() / low_goal.sum().clamp_min(1),
            "Tracking/high_height_goal_mae_m": (goal_error * high_goal).sum() / high_goal.sum().clamp_min(1),
        })
        return reward


class WlrClosedChainHeightPilotEnv(WlrClosedChainHeightMotionEnv):
    """Change height at rest; rehearse motion only with the nominal height goal."""

    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._nominal_motion = torch.zeros(self.num_envs, 2, device=self.device)

    def _gate_height_motion(self, env_ids=None):
        env_ids = slice(None) if env_ids is None else env_ids
        nominal_goal = (self._height_goal[env_ids] - self.cfg.target_height).abs() <= 1e-6
        command_returned = (self.commands[env_ids, 2] - self.cfg.target_height).abs() <= 1e-6
        self.commands[env_ids, :2] = self._nominal_motion[env_ids] * (nominal_goal & command_returned)[:, None]

    def _resample_commands(self, env_ids, position_xy, heading):
        super()._resample_commands(env_ids, position_xy, heading)
        self._nominal_motion[env_ids] = self.commands[env_ids, :2]
        self._gate_height_motion(env_ids)

    def _get_rewards(self):
        reward = super()._get_rewards()
        self._gate_height_motion()
        return reward


class WlrClosedChainHeightFeedbackEnv(WlrClosedChainHeightPilotEnv):
    cfg: WlrClosedChainHeightFeedbackCfg

    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._sensor_legs = [
            SixBarLeg(self.scene.stage, "/World/envs/env_0/Robot", side,
                      device=self.device, dtype=self.robot.data.joint_pos.dtype, wlr_frame=True)
            for side in ("left", "right")
        ]

    def _kinematic_feedback(self):
        gravity, _, _ = self._control_state()
        points, validity = [], []
        for i, leg in enumerate(self._sensor_legs):
            state = leg.forward(self.robot.data.joint_pos[:, self.hip_ids[2 * i:2 * i + 2]])
            p = state.wheel_center_m
            # The WLR constructor uses Rx(90) to express base XZ in a planar XY frame.
            points.append(torch.stack((p[:, 0], p[:, 2], -p[:, 1]), dim=-1))
            validity.append(state.reachable)
        points = torch.stack(points, dim=1)
        origins = torch.stack([torch.stack((leg.o_a[0], leg.wheel_z[0], -leg.o_a[1])) for leg in self._sensor_legs])
        height = estimate_support_heights(points, origins, gravity, self.cfg.sensor_wheel_radius, self._chassis_offset).reference_ground
        stagger = points[:, 0, 0] - points[:, 1, 0]
        features = torch.stack((height, self.commands[:, 2] - height, stagger), dim=-1)
        valid = validity[0] & validity[1] & torch.isfinite(features).all(-1)
        fallback = torch.zeros_like(features)
        fallback[:, 0] = self.cfg.target_height
        return torch.where(valid[:, None], features, fallback), valid, points

    def get_o_support_heights(self, grounded=None):
        """O is the hip axis intersecting each calibrated leg motion plane."""
        _, _, points = self._kinematic_feedback()
        gravity, _, _ = self._control_state()
        origins = torch.stack([torch.stack((leg.o_a[0], leg.wheel_z[0], -leg.o_a[1])) for leg in self._sensor_legs])
        return estimate_support_heights(points, origins, gravity, self.cfg.sensor_wheel_radius, self._chassis_offset, grounded)

    def _get_observations(self):
        base = super()._get_observations()
        features, _, _ = self._kinematic_feedback()
        policy = torch.cat((base["policy"], features), dim=-1)
        return {"policy": policy, "critic": torch.cat((policy, base["critic"][:, 25:]), dim=-1)}

    def _get_rewards(self):
        reward = super()._get_rewards()
        features, valid, _ = self._kinematic_feedback()
        self.extras["log"]["Sensors/kinematic_invalid_fraction"] = (~valid).float().mean()
        self.extras["log"]["Sensors/estimated_height_mae_mm"] = (features[:, 0] - self._chassis_height()).abs().mean() * 1000
        return reward


class WlrClosedChainTurnFocusEnv(WlrClosedChainSpeedCurriculumEnv):
    cfg: WlrClosedChainTurnFocusCfg

    def __init__(self, cfg, render_mode=None, **kwargs):
        if not 0 <= cfg.initial_yaw_stage < len(cfg.yaw_stages):
            raise ValueError("initial_yaw_stage must index yaw_stages.")
        limit = cfg.yaw_stages[cfg.initial_yaw_stage]
        cfg.yaw_command_range = (-limit, limit)
        cfg.yaw_tracking_sigma = max(0.01, (0.5 * limit) ** 2)
        super().__init__(cfg, render_mode, **kwargs)
        self.yaw_stage = cfg.initial_yaw_stage
        self._episode_yaw_stage = torch.full_like(self.episode_length_buf, self.yaw_stage)
        self._yaw_samples = torch.zeros(self.num_envs, 2, device=self.device)
        self._yaw_errors = torch.zeros_like(self._yaw_samples)
        self._yaw_absolute_errors = torch.zeros_like(self._yaw_samples)
        self._yaw_height_errors = torch.zeros_like(self._yaw_samples)
        self._yaw_peak_drift = torch.zeros_like(self._yaw_samples)
        self._yaw_alignment_errors = torch.zeros_like(self._yaw_samples)
        self._yaw_episodes = [0, 0]
        self._yaw_successes = [0, 0]

    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        limit = self.cfg.yaw_stages[self.yaw_stage]
        for direction in range(2):
            samples = self._yaw_samples[env_ids, direction]
            eligible = (samples >= 100) & (self._episode_yaw_stage[env_ids] == self.yaw_stage)
            bias = self._yaw_errors[env_ids, direction].abs() / samples.clamp_min(1)
            absolute_error = self._yaw_absolute_errors[env_ids, direction] / samples.clamp_min(1)
            height_error = self._yaw_height_errors[env_ids, direction] / samples.clamp_min(1)
            alignment_error = self._yaw_alignment_errors[env_ids, direction] / samples.clamp_min(1)
            success = (
                eligible & self.reset_time_outs[env_ids] & ~self.reset_terminated[env_ids]
                & (bias <= max(0.02, 0.1 * limit))
                & (absolute_error <= max(0.04, 0.2 * limit))
                & (height_error <= 0.006) & (self._yaw_peak_drift[env_ids, direction] <= 0.05)
            )
            if self.cfg.yaw_alignment_tolerance:
                success &= alignment_error <= self.cfg.yaw_alignment_tolerance
            self._yaw_episodes[direction] += int(eligible.sum())
            self._yaw_successes[direction] += int(success.sum())
            if eligible.any():
                side = "left" if direction == 0 else "right"
                log = self.extras.setdefault("log", {})
                log[f"TurnQualification/{side}_bias_rad_s"] = bias[eligible].mean()
                log[f"TurnQualification/{side}_mae_rad_s"] = absolute_error[eligible].mean()
                log[f"TurnQualification/{side}_height_mae_m"] = height_error[eligible].mean()
                log[f"TurnQualification/{side}_peak_drift_m"] = self._yaw_peak_drift[env_ids, direction][eligible].mean()
                log[f"TurnQualification/{side}_success_rate"] = success[eligible].float().mean()
                if self.cfg.yaw_alignment_tolerance:
                    log[f"TurnQualification/{side}_alignment_mae_mm"] = alignment_error[eligible].mean() * 1000
        if min(self._yaw_episodes) >= self.cfg.yaw_direction_window:
            rate = min(
                success / episodes for success, episodes in zip(self._yaw_successes, self._yaw_episodes)
            )
            if rate >= self.cfg.yaw_success_rate and self.yaw_stage < len(self.cfg.yaw_stages) - 1:
                self.yaw_stage += 1
                limit = self.cfg.yaw_stages[self.yaw_stage]
                self.cfg.yaw_command_range = (-limit, limit)
                self.cfg.yaw_tracking_sigma = max(0.01, (0.5 * limit) ** 2)
            self._yaw_episodes = [0, 0]
            self._yaw_successes = [0, 0]
        for values in (
            self._yaw_samples, self._yaw_errors, self._yaw_absolute_errors,
            self._yaw_height_errors, self._yaw_peak_drift, self._yaw_alignment_errors,
        ):
            values[env_ids] = 0
        self._episode_yaw_stage[env_ids] = self.yaw_stage
        super()._reset_idx(env_ids)

    def _get_motion_reward(self, velocity, angular, drift, height_error):
        reward = super()._get_motion_reward(velocity, angular, drift, height_error)
        settled = self.episode_length_buf.remainder(self._command_resample_steps) > 50
        turning = (
            settled & (self.commands[:, 0] == 0)
            & (self.commands[:, 1].abs() >= 0.5 * self.cfg.yaw_stages[self.yaw_stage])
        )
        masks = torch.stack((
            turning & (self.commands[:, 1] > 0), turning & (self.commands[:, 1] < 0),
        ), dim=-1)
        error = angular[:, 2] - self.commands[:, 1]
        self._yaw_samples += masks
        self._yaw_errors += error[:, None] * masks
        self._yaw_absolute_errors += error.abs()[:, None] * masks
        self._yaw_height_errors += height_error.abs()[:, None] * masks
        if self.cfg.yaw_alignment_tolerance:
            self._yaw_alignment_errors += self._wheel_fore_aft_error().abs()[:, None] * masks
        displacement = (self.origin_xy + drift - self._command_origin_xy).norm(dim=-1)
        self._yaw_peak_drift = torch.maximum(self._yaw_peak_drift, displacement[:, None] * masks)
        self.extras["log"]["Curriculum/yaw_stage"] = self.yaw_stage
        self.extras["log"]["Curriculum/yaw_limit_rad_s"] = self.cfg.yaw_stages[self.yaw_stage]
        return reward






