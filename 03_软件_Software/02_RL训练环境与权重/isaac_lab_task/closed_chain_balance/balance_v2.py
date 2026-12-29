"""Fresh ground-stage environment for the unified v2 observation contract.

Recovery/jump layouts are reserved, but their environments and airborne state
estimators are not implemented by this ground-stage adapter.
"""
import torch
from isaaclab.utils import configclass
from .joint_commands import WlrOHeightJointCfg, WlrOHeightJointEnv
from . import observations_v2 as obs


@configclass
class WlrObservationV2StandCfg(WlrOHeightJointCfg):
    observation_space = obs.ACTOR_DIM
    state_space = obs.CRITIC_DIM
    history_frames = obs.HISTORY_FRAMES
    zero_initial_actor_output = True
    speed_stages = (.05,)
    forward_command_range = (-.05, .05)
    forward_error_linear_scale = .05
    task_probabilities = (1., 0., 0., 0.)
    episode_length_s = 20.
    stand_drift_penalty_weight = 0.
    turn_drift_penalty_weight = 0.
    heading_penalty_weight = 6.
    log_heading_error = True


class WlrObservationV2StandEnv(WlrOHeightJointEnv):
    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._v2_history = obs.History(self.num_envs, self.device)
        self._v2_mode = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self._v2_phase = torch.full_like(self._v2_mode, obs.PHASE_INACTIVE)
        self._v2_progress = torch.zeros(self.num_envs, device=self.device)
        self._v2_jump_height = torch.zeros_like(self._v2_progress)
        self._v2_heading_reference = torch.zeros_like(self._v2_progress)

    def _reset_idx(self, env_ids):
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        if hasattr(self, "_v2_history"):
            self._v2_history.reset(ids)
        super()._reset_idx(ids)
        if hasattr(self, "_v2_mode"):
            self._v2_mode[ids] = obs.GROUND
            self._v2_phase[ids] = obs.PHASE_INACTIVE
            self._v2_progress[ids] = 0
            self._v2_jump_height[ids] = 0
            self._v2_heading_reference[ids] = self.initial_heading[ids]

    def _resample_commands(self, env_ids, position_xy, heading):
        super()._resample_commands(env_ids, position_xy, heading)
        # First curriculum stage: floating-base stand, not a stand fixture.
        self._joint_motion_goals[env_ids] = 0
        self._nominal_motion[env_ids] = 0
        self._height_goal[env_ids] = self.cfg.target_height
        self._extra_goals[env_ids] = 0
        self._joint_alternating[env_ids] = False

    def _heading_reference(self):
        if hasattr(self, "_v2_heading_reference"):
            return self._v2_heading_reference
        return super()._heading_reference()

    def _pre_physics_step(self, actions):
        self._v2_heading_reference += self.commands[:, 1] * self.step_dt
        self._v2_heading_reference[:] = torch.atan2(self._v2_heading_reference.sin(), self._v2_heading_reference.cos())
        super()._pre_physics_step(actions)

    def set_task_mode(self, mode):
        if mode != obs.GROUND:
            raise NotImplementedError("This is the v2 ground stage; recovery/jump environments are not implemented")
        self._v2_mode[:] = mode

    def _get_observations(self):
        gravity, true_velocity, angular = self._control_state()
        _, heights, stagger, vx, valid = self._proprioception()
        if not valid.all():
            raise RuntimeError("Invalid encoder kinematics")
        home = self.robot.data.default_joint_pos[:, self.hip_ids]
        positions = self.robot.data.joint_pos[:, self.hip_ids] - home
        velocities = self.robot.data.joint_vel[:, self.motor_ids]
        executed = torch.zeros(self.num_envs, 6, device=self.device)
        executed[:, self.hip_action_columns] = (self.robot.data.joint_pos_target[:, self.hip_ids] - home) / .6
        executed[:, self.wheel_action_columns] = self.robot.data.joint_vel_target[:, self.wheel_ids] / self.cfg.wheel_action_scale
        commands = torch.cat((self.commands, self._extra_commands), -1)
        frame = obs.pack_frame(angular, gravity, commands, positions, velocities, executed, heights, stagger, vx)
        heading = self._heading(self.robot.data.root_link_quat_w)
        context = obs.pack_context(self._v2_mode, self._v2_phase, self._v2_progress,
                                   self._v2_jump_height, self._v2_heading_reference-heading)
        policy = torch.cat((self._v2_history.push(frame, self.common_step_counter), context), -1)
        true_height = self._chassis_height()
        xy = self.robot.data.root_link_pos_w[:, :2] - self.origin_xy
        critic = obs.pack_critic(frame, context, true_velocity, true_height, xy)
        return {"policy": policy, "critic": critic}
