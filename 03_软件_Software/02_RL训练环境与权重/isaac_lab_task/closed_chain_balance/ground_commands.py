"""Deployable five-command proprioception with oldest-to-current history."""

import torch

from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply_inverse, quat_mul

from .balance_env import (
    ClosedChainBalanceEnv, WlrClosedChainFlatTrackingEnv,
    WlrClosedChainHeightFeedbackCfg, WlrClosedChainHeightFeedbackEnv,
)
from .support_height import estimate_support_heights


@configclass
class WlrGroundCommandsCfg(WlrClosedChainHeightFeedbackCfg):
    observation_space = 175
    state_space = 41
    history_frames = 5
    speed_stages = (0.05,)
    forward_command_range = (-0.05, 0.05)
    forward_tracking_sigma = (0.35 * 0.05) ** 2
    forward_tracking_sigma_min = 0.0
    yaw_command_range = (-0.10, 0.10)
    stand_fraction = 0.6
    turn_fraction = 0.25
    command_resample_s = 4.0
    leg_difference_limit = 0.002
    leg_difference_edge_fraction = 0.0
    straight_speed_edge_fraction = 0.0
    zero_yaw_rate_penalty_weight = 0.0
    zero_yaw_rate_scale = 0.02
    stagger_limit = 0.004
    differential_slew_m_s = 0.003
    stagger_slew_m_s = 0.02
    leg_difference_reward_weight = 3.0
    leg_difference_sigma = 0.002 ** 2
    leg_difference_error_weight = 0.5
    stagger_reward_weight = 2.0
    stagger_sigma = 0.002 ** 2
    smoothness_all_motion = False
    new_command_warmup_steps = 3200
    task_probabilities = (0.40, 0.35, 0.15, 0.10)


@configclass
class WlrGroundCommandsFocusCfg(WlrGroundCommandsCfg):
    task_probabilities = (0.20, 0.50, 0.25, 0.05)
    new_command_warmup_steps = 1
    height_error_penalty_weight = 1.5
    leg_difference_error_weight = 1.0


@configclass
class WlrGroundCommandsExploreCfg(WlrGroundCommandsFocusCfg):
    """Allow useful leg exploration while retaining physical motion damping."""

    turn_hip_target_speed_penalty_weight = 0.2
    task_probabilities = (0.15, 0.65, 0.15, 0.05)


class WlrGroundCommandsEnv(WlrClosedChainHeightFeedbackEnv):
    """Commands are vx, yaw, height, L_left-L_right, x_left-x_right (SI)."""

    cfg: WlrGroundCommandsCfg

    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._extra_commands = torch.zeros(self.num_envs, 2, device=self.device)
        self._extra_goals = torch.zeros_like(self._extra_commands)
        self._cross_sign = torch.ones(self.num_envs, device=self.device)
        self._manual_commands = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._task_modes = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self._history = torch.zeros(self.num_envs, 5, 35, device=self.device)
        self._history_valid = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._history_step = -1
        self._hip_origins = torch.stack([
            torch.stack((leg.o_a[0], leg.wheel_z[0], -leg.o_a[1]))
            for leg in self._sensor_legs
        ])

    def _reset_idx(self, env_ids):
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        if hasattr(self, "_history_valid"):
            self._history_valid[ids] = False
            self._extra_commands[ids] = 0.0
            self._cross_sign[ids] = torch.where(torch.rand(len(ids), device=self.device) < .5, -1., 1.)
        # Flat reset restores the nominal height before our command sampler.
        WlrClosedChainFlatTrackingEnv._reset_idx(self, ids)

    def _resample_commands(self, env_ids, position_xy, heading):
        # Parent samples the nominal motion rehearsal and the existing height goal.
        WlrClosedChainHeightFeedbackEnv._resample_commands(self, env_ids, position_xy, heading)
        n = len(env_ids)
        self._manual_commands[env_ids] = False
        draw = torch.rand(n, device=self.device)
        p0, p1, p2, p3 = self.cfg.task_probabilities
        if abs(p0 + p1 + p2 + p3 - 1.0) > 1e-6 or min(p0, p1, p2, p3) < 0:
            raise ValueError("Task probabilities must be nonnegative and sum to one.")
        nominal = draw < p0
        height = (draw >= p0) & (draw < p0 + p1)
        differential = (draw >= p0 + p1) & (draw < p0 + p1 + p2)
        cross = draw >= p0 + p1 + p2
        self._task_modes[env_ids] = torch.where(nominal, 0, torch.where(height, 1, torch.where(differential, 2, 3)))
        self._height_goal[env_ids] = torch.where(
            height, self._height_goal[env_ids], self.cfg.target_height
        )
        # Resample height-only rows independently, including both endpoints.
        low, high = self.cfg.height_command_range
        h = torch.empty(n, device=self.device).uniform_(low, high)
        edge = torch.rand(n, device=self.device) < 0.6
        h = torch.where(edge, torch.where(torch.rand(n, device=self.device) < .5, low, high), h)
        self._height_goal[env_ids] = torch.where(height, h, self.cfg.target_height)
        self._nominal_motion[env_ids[~nominal]] = 0.0
        self._extra_goals[env_ids] = 0.0
        d = torch.empty(n, device=self.device).uniform_(-self.cfg.leg_difference_limit, self.cfg.leg_difference_limit)
        if self.cfg.leg_difference_edge_fraction:
            edge = torch.rand_like(d) < self.cfg.leg_difference_edge_fraction
            sign = torch.where(torch.rand_like(d) < .5, -1., 1.)
            d = torch.where(edge, sign * self.cfg.leg_difference_limit, d)
        self._extra_goals[env_ids, 0] = d * differential
        self._cross_sign[env_ids[cross]] *= -1
        self._extra_goals[env_ids, 1] = self._cross_sign[env_ids] * self.cfg.stagger_limit * cross
        ramp = min(1.0, self.common_step_counter / self.cfg.new_command_warmup_steps)
        self._height_goal[env_ids] = self.cfg.target_height + ramp * (self._height_goal[env_ids] - self.cfg.target_height)
        self._extra_goals[env_ids] *= ramp
        self._gate_height_motion(env_ids)

    def set_task_commands(self, values, env_ids=None):
        """Set [vx,yaw,height,length_difference,stagger]; freeze random resampling externally."""
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        values = torch.as_tensor(values, device=self.device, dtype=self.commands.dtype)
        if values.shape == (5,):
            values = values.expand(len(ids), -1)
        if values.shape != (len(ids), 5) or not torch.isfinite(values).all():
            raise ValueError("Expected finite commands with shape (N, 5).")
        low, high = self.cfg.height_command_range
        valid = (
            (values[:, 0].abs() <= max(abs(x) for x in self.cfg.forward_command_range) + 1e-6)
            & (values[:, 1].abs() <= max(abs(x) for x in self.cfg.yaw_command_range) + 1e-6)
            & (values[:, 2] >= low) & (values[:, 2] <= high)
            & (values[:, 3].abs() <= self.cfg.leg_difference_limit)
            & (values[:, 4].abs() <= self.cfg.stagger_limit)
        )
        if not valid.all():
            raise ValueError("Commands exceed this initial curriculum's validated training limits.")
        self._height_goal[ids] = values[:, 2]
        self._extra_goals[ids] = values[:, 3:5]
        self._nominal_motion[ids] = values[:, :2]
        # Explicit callers may combine commands; training starts with isolated goals.
        self.commands[ids, :2] = values[:, :2]
        self._manual_commands[ids] = True
        self._task_modes[ids] = 4

    def _proprioception(self):
        gravity, _, angular = self._control_state()
        points, point_rates, carrier_rates, validity = [], [], [], []
        for i, leg in enumerate(self._sensor_legs):
            ids = self.hip_ids[2 * i:2 * i + 2]
            state = leg.forward(self.robot.data.joint_pos[:, ids], jacobian=True)
            p = state.wheel_center_m
            j = state.wheel_jacobian
            points.append(torch.stack((p[:, 0], p[:, 2], -p[:, 1]), -1))
            jb = torch.stack((j[:, 0], j[:, 2], -j[:, 1]), dim=1)
            qd_leg = self.robot.data.joint_vel[:, ids]
            point_rates.append((jb @ qd_leg.unsqueeze(-1)).squeeze(-1))
            carrier_rates.append(
                leg.active_signs[1] * qd_leg[:, 1]
                + leg.passive_signs[3] * (state.passive_jacobian[:, 3] * qd_leg).sum(-1)
            )
            validity.append(state.reachable)
        points = torch.stack(points, 1)
        point_rates = torch.stack(point_rates, 1)
        relative = points - self._chassis_offset[:, None, :]
        height = estimate_support_heights(
            points, self._hip_origins, gravity, self.cfg.sensor_wheel_radius, self._chassis_offset
        ).reference_ground
        lengths = (points - self._hip_origins).norm(dim=-1)
        stagger = points[:, 0, 0] - points[:, 1, 0]
        qd = self.robot.data.joint_vel[:, self.wheel_ids]
        spin = torch.stack((-qd[:, 0], qd[:, 1]), -1) + angular[:, 1:2] + torch.stack(carrier_rates, -1)
        projection = (-gravity[:, 2] / gravity[:, (0, 2)].norm(dim=-1).clamp_min(.1))[:, None]
        rim_speed = self.cfg.sensor_wheel_radius * spin * projection
        rotational = torch.cross(angular[:, None, :].expand_as(relative), relative, dim=-1)
        vx_est = (rim_speed - point_rates[:, :, 0] - rotational[:, :, 0]).mean(-1)
        valid = validity[0] & validity[1]
        return height, lengths, stagger, vx_est, valid

    def _get_observations(self):
        base = ClosedChainBalanceEnv._get_observations(self)
        h, lengths, stagger, vx_est, valid = self._proprioception()
        extra = torch.stack((
            self._extra_commands[:, 0], self._extra_commands[:, 1],
            lengths[:, 0], lengths[:, 1], h, self.commands[:, 2] - h,
            self._extra_commands[:, 0] - (lengths[:, 0] - lengths[:, 1]),
            stagger, self._extra_commands[:, 1] - stagger, vx_est,
        ), -1)
        if not (valid & torch.isfinite(extra).all(-1)).all():
            raise RuntimeError("Invalid encoder kinematics inside the ground-command workspace.")
        # New length features use centimeters to avoid the normalizer epsilon
        # overwhelming millimeter-scale commands. Public commands remain SI.
        frame = torch.cat((base["policy"], extra), -1)
        frame[:, 8] *= 100.0
        frame[:, 25:34] *= 100.0
        if self._history_step != self.common_step_counter:
            self._history[:] = torch.roll(self._history, -1, dims=1)
            self._history_step = self.common_step_counter
        self._history[:, -1] = frame
        fresh = ~self._history_valid
        self._history[fresh] = frame[fresh, None, :]
        self._history_valid[:] = True
        # Rollout storage retains this tensor until AFTER env.step(). Returning
        # a view lets the next history update overwrite the sampled old state.
        return {"policy": self._history.flatten(1).clone(), "critic": torch.cat((frame, base["critic"][:, 25:]), -1)}

    def _wheel_fore_aft_penalty(self, error=None):
        error = self._wheel_fore_aft_error() - self._extra_commands[:, 1] if error is None else error
        return super()._wheel_fore_aft_penalty(error)

    def _get_motion_reward(self, velocity, angular, drift, height_error):
        reward = WlrClosedChainFlatTrackingEnv._get_motion_reward(self, velocity, angular, drift, height_error)
        quat = quat_mul(self.robot.data.root_link_quat_w, self.frame_offset)
        relative = self._wheel_axle_centers_w() - self.robot.data.root_link_pos_w[:, None, :]
        actual = quat_apply_inverse(quat[:, None, :].expand(-1, 2, -1).reshape(-1, 4), relative.reshape(-1, 3)).reshape(self.num_envs, 2, 3)
        lengths = (actual - self._hip_origins).norm(dim=-1)
        length_error = lengths[:, 0] - lengths[:, 1] - self._extra_commands[:, 0]
        stagger_error = actual[:, 0, 0] - actual[:, 1, 0] - self._extra_commands[:, 1]
        ramp = min(1.0, self.common_step_counter / self.cfg.new_command_warmup_steps)
        reward += ramp * (
            self.cfg.leg_difference_reward_weight * torch.exp(-length_error.square() / self.cfg.leg_difference_sigma)
            - self.cfg.leg_difference_error_weight * length_error.abs() / .005
            + self.cfg.stagger_reward_weight * torch.exp(-stagger_error.square() / self.cfg.stagger_sigma)
        )
        self.extras["log"].update({
            "Tracking/leg_difference_mae_mm": length_error.abs().mean() * 1000,
            "Tracking/stagger_command_mae_mm": stagger_error.abs().mean() * 1000,
            "Commands/leg_difference_abs_mm": self._extra_commands[:, 0].abs().mean() * 1000,
            "Commands/stagger_abs_mm": self._extra_commands[:, 1].abs().mean() * 1000,
            "Tracking/height_final_goal_mae_mm": (self._chassis_height() - self._height_goal).abs().mean() * 1000,
            "Tracking/stagger_final_goal_mae_mm": (actual[:, 0, 0] - actual[:, 1, 0] - self._extra_goals[:, 1]).abs().mean() * 1000,
            "Curriculum/new_command_weight": ramp,
        })
        for mode, name in enumerate(("nominal", "height", "leg_difference", "cross")):
            mask = self._task_modes == mode
            self.extras["log"][f"Tasks/{name}_fraction"] = mask.float().mean()
            self.extras["log"][f"Tasks/{name}_height_mae_mm"] = (
                (height_error.abs() * mask).sum() / mask.sum().clamp_min(1) * 1000
            )
        return reward

    def _get_rewards(self):
        # Bypass height-pilot motion gating: explicit five-command callers may
        # combine goals; our sampler still starts with stationary isolated goals.
        reward = WlrClosedChainFlatTrackingEnv._get_rewards(self)
        rates = torch.tensor((self.cfg.differential_slew_m_s, self.cfg.stagger_slew_m_s), device=self.device) * self.step_dt
        self._extra_commands += (self._extra_goals - self._extra_commands).clamp(-rates, rates)
        motion = self.commands[:, :2].clone()
        self._gate_height_motion()
        self.commands[self._manual_commands, :2] = motion[self._manual_commands]
        return reward
