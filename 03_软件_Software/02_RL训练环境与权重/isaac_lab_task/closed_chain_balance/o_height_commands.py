"""Explicit O-to-ground vertical support-height task; legacy tasks unchanged."""
import torch

from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply, quat_mul

from .ground_commands import WlrGroundCommandsEnv, WlrGroundCommandsFocusCfg
from .balance_env import ClosedChainBalanceEnv, WlrClosedChainFlatTrackingEnv
from .support_height import estimate_support_heights


@configclass
class WlrOHeightCfg(WlrGroundCommandsFocusCfg):
    target_height = 0.1613
    height_stages = ((0.1613, 0.1613), (0.158, 0.165))


class WlrOHeightEnv(WlrGroundCommandsEnv):
    cfg: WlrOHeightCfg

    def _o_heights_true(self):
        quat = self.robot.data.root_link_quat_w
        points = quat_apply(
            quat[:, None, :].expand(-1, 2, -1).reshape(-1, 4),
            self._hip_origins.expand(self.num_envs, -1, -1).reshape(-1, 3),
        ).reshape(self.num_envs, 2, 3) + self.robot.data.root_link_pos_w[:, None, :]
        return points[:, :, 2]

    def _chassis_height(self):
        # All rewards/termination height in THIS task use the O midpoint.
        return self._o_heights_true().mean(-1)

    def _termination_height(self):
        # Preserve the old physical fall/safety threshold independently of
        # the selected command/reward height reference.
        return ClosedChainBalanceEnv._chassis_height(self)

    def _control_state(self):
        gravity, velocity, angular = super()._control_state()
        if hasattr(self, "_hip_origins"):
            offset = self._hip_origins.mean(0) - self._chassis_offset
            velocity = velocity + torch.cross(angular, offset.expand_as(angular), dim=-1)
        return gravity, velocity, angular

    def _proprioception(self):
        _, _, stagger, vx, valid = super()._proprioception()
        _, _, points = self._kinematic_feedback()
        gravity, _, angular = self._control_state()
        h = estimate_support_heights(points, self._hip_origins, gravity, self.cfg.sensor_wheel_radius)
        offset = self._hip_origins.mean(0) - self._chassis_offset
        vx = vx + torch.cross(angular, offset.expand_as(angular), dim=-1)[:, 0]
        return h.o_midpoint_ground, h.o_ground, stagger, vx, valid & h.valid

    def _get_motion_reward(self, velocity, angular, drift, height_error):
        reward = WlrClosedChainFlatTrackingEnv._get_motion_reward(self, velocity, angular, drift, height_error)
        support = self._o_heights_true()
        diff_error = support[:, 0] - support[:, 1] - self._extra_commands[:, 0]
        stagger_error = self._wheel_fore_aft_error() - self._extra_commands[:, 1]
        ramp = min(1.0, self.common_step_counter / self.cfg.new_command_warmup_steps)
        reward += ramp * (
            self.cfg.leg_difference_reward_weight * torch.exp(-diff_error.square() / self.cfg.leg_difference_sigma)
            - self.cfg.leg_difference_error_weight * diff_error.abs() / .005
            + self.cfg.stagger_reward_weight * torch.exp(-stagger_error.square() / self.cfg.stagger_sigma)
        )
        self.extras["log"].update({
            "Tracking/O_height_goal_mae_mm": (self._chassis_height() - self._height_goal).abs().mean() * 1000,
            "Tracking/O_support_difference_mae_mm": diff_error.abs().mean() * 1000,
            "Tracking/stagger_command_mae_mm": stagger_error.abs().mean() * 1000,
        })
        return reward


@configclass
class WlrOHeightCompensatedCfg(WlrOHeightCfg):
    height_integral_gain = 0.4
    height_joint_comp_limit = 0.08
    height_joint_comp_step = 0.001
    height_contact_consistency_m = 0.003


class WlrOHeightCompensatedEnv(WlrOHeightEnv):
    """Ground-only, bounded encoder/IMU height integral correction to leg PD.

    No simulator world height is used by this controller. Jump/recovery must
    bypass this ground-only action path. Contact flags freeze integration but
    cannot detect both wheels flying together or cancel an existing offset.
    """

    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._height_comp = torch.zeros(self.num_envs, 4, device=self.device)
        self._previous_height_comp = torch.zeros_like(self._height_comp)
        self._grounded = torch.ones(self.num_envs, 2, dtype=torch.bool, device=self.device)
        self._height_comp_active = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)

    def set_grounded(self, grounded):
        values = torch.as_tensor(grounded, device=self.device, dtype=torch.bool)
        self._grounded[:] = values.expand(self.num_envs, 2)

    def _reset_idx(self, env_ids):
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        if hasattr(self, "_height_comp"):
            self._height_comp[ids] = 0
            self._previous_height_comp[ids] = 0
            self._grounded[ids] = True
        super()._reset_idx(ids)

    def _hip_target_offsets(self, actions=None):
        base = super()._hip_target_offsets(actions)
        if not hasattr(self, "_height_comp"):
            return base
        comp = self._previous_height_comp if actions is self.last_actions else self._height_comp
        return (base + comp).clamp(self._hip_target_lower, self._hip_target_upper)

    def _pre_physics_step(self, actions):
        super()._pre_physics_step(actions)
        self._previous_height_comp.copy_(self._height_comp)
        height, _, _, _, valid = self._proprioception()
        gravity, _, _ = self._control_state()
        _, _, points = self._kinematic_feedback()
        separation = ((points[:, 0] - points[:, 1]) * gravity).sum(-1).abs()
        active = (
            valid & self._grounded.all(-1) & (self.episode_length_buf > 30)
            & (gravity[:, 2] < -0.95) & (separation < self.cfg.height_contact_consistency_m)
        )
        self._height_comp_active.copy_(active)
        error = (self.commands[:, 2] - height).clamp(-0.015, 0.015)
        dp = gravity[:, (0, 2)] * (self.cfg.height_integral_gain * error * self.step_dt)[:, None]
        increments = []
        for i, leg in enumerate(self._sensor_legs):
            state = leg.forward(self.robot.data.joint_pos[:, self.hip_ids[2*i:2*i+2]], jacobian=True)
            j = torch.stack((state.wheel_jacobian[:, 0], -state.wheel_jacobian[:, 1]), 1)
            usable = active & state.reachable & torch.isfinite(j).all(-1).all(-1)
            j = torch.where(usable[:, None, None], j, torch.eye(2, device=self.device))
            safe_dp = torch.where(usable[:, None], dp, 0.0)
            dq = torch.linalg.solve(
                j.transpose(-1, -2) @ j + torch.eye(2, device=self.device) * 1e-7,
                j.transpose(-1, -2) @ safe_dp.unsqueeze(-1),
            ).squeeze(-1)
            increments.append(dq.clamp(-self.cfg.height_joint_comp_step, self.cfg.height_joint_comp_step))
        candidate = (self._height_comp + torch.cat(increments, -1) * active[:, None]).clamp(
            -self.cfg.height_joint_comp_limit, self.cfg.height_joint_comp_limit
        )
        base = super()._hip_target_offsets()
        # Back-calculation prevents windup against policy and physical angle limits.
        candidate = (base + candidate).clamp(self._hip_target_lower, self._hip_target_upper) - base
        self._height_comp.copy_(candidate)

    def _get_rewards(self):
        reward = super()._get_rewards()
        self.extras["log"].update({
            "HeightComp/active_fraction": self._height_comp_active.float().mean(),
            "HeightComp/max_joint_offset_rad": self._height_comp.abs().max(),
            "HeightComp/saturation_fraction": (
                self._height_comp.abs() >= self.cfg.height_joint_comp_limit - 1e-6
            ).any(-1).float().mean(),
        })
        return reward


@configclass
class WlrOHeightConsolidationCfg(WlrOHeightCompensatedCfg):
    """Rehearse motion after introducing the bounded height correction."""

    task_probabilities = (0.55, 0.25, 0.10, 0.10)
    command_resample_s = 6.0
    episode_length_s = 15.0
    forward_error_linear_weight = 1.0
    forward_error_linear_scale = 0.05
    stagger_error_linear_weight = 0.75
    stagger_error_linear_scale = 0.005


class WlrOHeightConsolidationEnv(WlrOHeightCompensatedEnv):
    def _get_motion_reward(self, velocity, angular, drift, height_error):
        reward = super()._get_motion_reward(velocity, angular, drift, height_error)
        speed_error = (velocity[:, 0] - self.commands[:, 0]).abs()
        stagger_error = (self._wheel_fore_aft_error() - self._extra_commands[:, 1]).abs()
        # Dense errors retain a learning signal outside the narrow Gaussians.
        # Stagger follows the signed command, including intentional cross steps.
        speed_cost = self.cfg.forward_error_linear_weight * (
            speed_error / self.cfg.forward_error_linear_scale
        ).clamp_max(4.0)
        stagger_cost = self.cfg.stagger_error_linear_weight * (
            stagger_error / self.cfg.stagger_error_linear_scale
        ).clamp_max(4.0)
        self.extras["log"].update({
            "Consolidation/speed_cost": speed_cost.mean(),
            "Consolidation/stagger_cost": stagger_cost.mean(),
        })
        if self.cfg.zero_yaw_rate_penalty_weight:
            zero_yaw_cost = self.cfg.zero_yaw_rate_penalty_weight * (
                angular[:, 2].abs() / self.cfg.zero_yaw_rate_scale
            ).clamp_max(4.0) * (self.commands[:, 1] == 0)
            self.extras["log"]["Consolidation/zero_yaw_cost"] = zero_yaw_cost.mean()
            reward -= zero_yaw_cost
        return reward - speed_cost - stagger_cost


@configclass
class WlrOHeightSpeedPrecisionCfg(WlrOHeightConsolidationCfg):
    """Correct residual drift without changing the learned action interface."""

    forward_error_linear_weight = 3.0
    height_error_penalty_weight = 2.0
    task_probabilities = (0.60, 0.20, 0.10, 0.10)


@configclass
class WlrOHeightResponseCfg(WlrOHeightSpeedPrecisionCfg):
    """Faster support-height response with more straight-speed rehearsal."""

    height_integral_gain = 0.8
    forward_tracking_weight = 4.0
    command_edge_fraction = 0.75
    stand_fraction = 0.40
    task_probabilities = (0.65, 0.20, 0.075, 0.075)


@configclass
class WlrOHeightWheelRepairCfg(WlrOHeightSpeedPrecisionCfg):
    """Repair signed longitudinal speed while rehearsing the existing skills."""

    task_probabilities = (0.85, 0.05, 0.05, 0.05)
    forward_error_linear_weight = 5.0
    forward_tracking_weight = 5.0
    forward_tracking_sigma_fraction = 0.20
    stand_fraction = 0.20
    turn_fraction = 0.25


@configclass
class WlrOHeightWheelRepairCoordinatedCfg(WlrOHeightWheelRepairCfg):
    command_resample_s = 12.0
    episode_length_s = 30.0


@configclass
class WlrOHeightGroundRehearsalCfg(WlrOHeightWheelRepairCoordinatedCfg):
    """Rehearse yaw and support height while retaining repaired signed speed."""

    task_probabilities = (0.65, 0.20, 0.075, 0.075)
    stand_fraction = 0.25
    turn_fraction = 0.40
    yaw_edge_fraction = 0.75


@configclass
class WlrOHeightGroundRehearsalHeightFixCfg(WlrOHeightGroundRehearsalCfg):
    """Reach the high pose within a command interval and existing joint limits."""

    height_joint_comp_limit = 0.12
    height_integral_gain = 0.8


@configclass
class WlrOHeightGroundPrecisionCfg(WlrOHeightGroundRehearsalHeightFixCfg):
    """Recover signed speed gain and the missing differential-height endpoint."""

    task_probabilities = (0.65, 0.10, 0.15, 0.10)
    straight_speed_edge_fraction = 0.60
    leg_difference_edge_fraction = 0.75
    forward_error_linear_weight = 8.0
    forward_tracking_weight = 6.0
    leg_difference_reward_weight = 4.0
    leg_difference_error_weight = 2.0
    leg_difference_sigma = 0.0015 ** 2


@configclass
class WlrOHeightGroundRetuneCfg(WlrOHeightGroundRehearsalHeightFixCfg):
    """Conservative reward recovery with real signed endpoint rehearsal."""

    task_probabilities = (0.70, 0.10, 0.10, 0.10)
    straight_speed_edge_fraction = 0.60
    leg_difference_edge_fraction = 0.75


@configclass
class WlrOHeightGroundPosePrecisionCfg(WlrOHeightGroundRetuneCfg):
    """Observable yaw-rate regulation and more signed leg-pose rehearsal."""

    task_probabilities = (0.55, 0.10, 0.20, 0.15)
    zero_yaw_rate_penalty_weight = 0.5
    # Absolute heading error is absent from the 35-feature policy frame.
    # Keep it as a diagnostic; train the observed yaw rate instead.
    heading_penalty_weight = 0.0
    log_heading_error = True


@configclass
class WlrOHeightSpeed010Cfg(WlrOHeightGroundPosePrecisionCfg):
    """First speed-expansion lesson, with a small amount of pose rehearsal."""

    speed_stages = (0.10,)
    forward_command_range = (-0.10, 0.10)
    forward_error_linear_scale = 0.10
    task_probabilities = (0.85, 0.05, 0.05, 0.05)
    turn_fraction = 0.25


class WlrOHeightWheelRepairEnv(WlrOHeightConsolidationEnv):
    def _resample_commands(self, env_ids, position_xy, heading):
        super()._resample_commands(env_ids, position_xy, heading)
        ids = env_ids[(self._task_modes[env_ids] == 0) & (self.commands[env_ids, 1] == 0)]
        # Equal probability for reverse, half reverse, stop, half forward, forward.
        limit = max(abs(v) for v in self.cfg.forward_command_range)
        levels = torch.randint(-2, 3, (len(ids),), device=self.device) * (limit / 2)
        if self.cfg.straight_speed_edge_fraction:
            edge = torch.rand(len(ids), device=self.device) < self.cfg.straight_speed_edge_fraction
            sign = torch.where(torch.rand(len(ids), device=self.device) < .5, -1., 1.)
            levels = torch.where(edge, sign * limit, levels)
        self._nominal_motion[ids, 0] = levels
        self._gate_height_motion(ids)

    def _get_motion_reward(self, velocity, angular, drift, height_error):
        reward = super()._get_motion_reward(velocity, angular, drift, height_error)
        for name, mask in (
            ("forward", self.commands[:, 0] > 0),
            ("reverse", self.commands[:, 0] < 0),
            ("stop", self.commands[:, 0] == 0),
        ):
            self.extras["log"][f"WheelRepair/{name}_mae_m_s"] = (
                ((velocity[:, 0] - self.commands[:, 0]).abs() * mask).sum()
                / mask.sum().clamp_min(1)
            )
        return reward

