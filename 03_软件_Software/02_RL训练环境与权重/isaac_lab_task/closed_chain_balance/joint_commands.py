"""Joint ground-command training with smooth motion and commanded cross steps."""
import torch
from isaaclab.utils import configclass
from .o_height_commands import WlrOHeightGroundPosePrecisionCfg, WlrOHeightWheelRepairEnv


@configclass
class WlrOHeightJointCfg(WlrOHeightGroundPosePrecisionCfg):
    joint_training = True
    speed_stages = (0.10,)
    forward_command_range = (-0.10, 0.10)
    forward_error_linear_scale = 0.10
    task_probabilities = (0.20, 0.20, 0.40, 0.20)
    motion_acceleration_limits = (0.30, 0.60)
    alternating_period_range_s = (3.0, 5.0)
    max_episode_displacement = 20.0


class WlrOHeightJointEnv(WlrOHeightWheelRepairEnv):
    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._joint_motion_goals = torch.zeros(self.num_envs, 2, device=self.device)
        self._joint_modes = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self._joint_alternating = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._joint_phase = torch.zeros(self.num_envs, device=self.device)
        self._joint_period = torch.full_like(self._joint_phase, 4.)
        self._joint_amplitude = torch.full_like(self._joint_phase, cfg.stagger_limit)

    def _reset_idx(self, env_ids):
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        if hasattr(self, "_joint_motion_goals"):
            self.commands[ids, :2] = 0
            self._joint_motion_goals[ids] = 0
            self._joint_alternating[ids] = False
        super()._reset_idx(ids)

    def _gate_height_motion(self, env_ids=None):
        # Motion is permitted at every supported height in this task.
        # It is applied once, after scoring the previous command, below.
        pass

    def set_task_commands(self, values, env_ids=None):
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        current = self.commands[ids, :2].clone()
        super().set_task_commands(values, ids)
        self._joint_motion_goals[ids] = self._nominal_motion[ids]
        self.commands[ids, :2] = current
        self._joint_alternating[ids] = False
        self._joint_modes[ids] = -1

    def _resample_commands(self, env_ids, position_xy, heading):
        n = len(env_ids)
        rand = lambda: torch.rand(n, device=self.device)
        probabilities = torch.tensor(self.cfg.task_probabilities, device=self.device)
        if (probabilities < 0).any() or abs(float(probabilities.sum())-1) > 1e-6:
            raise ValueError("Joint task probabilities must sum to one")
        modes = torch.bucketize(rand(), probabilities.cumsum(0)[:-1])
        limit = max(abs(v) for v in self.cfg.forward_command_range)
        vx = (rand()*2-1) * limit
        vx = torch.where(rand() < .5, torch.where(rand() < .5, -limit, limit), vx)
        vx = torch.where(rand() < .20, torch.where(rand() < .5, -.05, .05), vx)
        yaw = (rand()*2-1) * max(abs(v) for v in self.cfg.yaw_command_range)
        yaw = torch.where(rand() < .75, torch.where(yaw < 0, -.1, .1), yaw)
        role = rand()
        # Straight, turn-in-place, curve, stop: 55%, 15%, 15%, 15%.
        motion = torch.stack((torch.where((role < .55) | ((role >= .70) & (role < .85)), vx, 0.),
                              torch.where((role >= .55) & (role < .85), yaw, 0.)), -1)
        motion[modes == 1] = 0
        alternating = modes == 3
        motion[alternating, 0] = torch.where(rand()[alternating] < .2, 0., vx[alternating])
        motion[alternating, 1] = 0

        low, high = self.cfg.height_command_range
        height = low + rand()*(high-low)
        height = torch.where(rand() < .6, torch.where(rand() < .5, low, high), height)
        diff = (rand()*2-1) * self.cfg.leg_difference_limit
        diff = torch.where(rand() < .75, torch.where(rand() < .5, -self.cfg.leg_difference_limit, self.cfg.leg_difference_limit), diff)
        stagger = (rand()*2-1) * self.cfg.stagger_limit
        stagger = torch.where(rand() < .75, torch.where(rand() < .5, -self.cfg.stagger_limit, self.cfg.stagger_limit), stagger)
        axis = torch.randint(0, 3, (n,), device=self.device)
        h_on = ((modes == 1) & (axis == 0)) | ((modes >= 2) & (rand() < .5))
        d_on = ((modes == 1) & (axis == 1)) | ((modes >= 2) & (rand() < .5))
        x_on = ((modes == 1) & (axis == 2)) | ((modes == 2) & (rand() < .5))
        height = torch.where(h_on, height, self.cfg.target_height)
        diff = torch.where(d_on, diff, 0.)
        stagger = torch.where(x_on, stagger, 0.)
        phase = rand()*2*torch.pi
        amplitude = self.cfg.stagger_limit * (.5 + .5*rand())
        amplitude = torch.where(rand() < .5, self.cfg.stagger_limit, amplitude)
        stagger = torch.where(alternating, amplitude*phase.sin(), stagger)

        self._height_goal[env_ids] = height
        self._extra_goals[env_ids] = torch.stack((diff, stagger), -1)
        self._nominal_motion[env_ids] = motion
        self._joint_motion_goals[env_ids] = motion
        self._joint_modes[env_ids] = modes
        self._joint_alternating[env_ids] = alternating
        self._joint_phase[env_ids] = phase
        lo, hi = self.cfg.alternating_period_range_s
        self._joint_period[env_ids] = lo + rand()*(hi-lo)
        self._joint_amplitude[env_ids] = amplitude
        self._manual_commands[env_ids] = True
        self._task_modes[env_ids] = 4
        self._command_origin_xy[env_ids] = position_xy
        self._command_heading[env_ids] = heading

    def _get_rewards(self):
        mask = self._joint_alternating
        self._joint_phase[mask] = (self._joint_phase[mask] + 2*torch.pi*self.step_dt/self._joint_period[mask]) % (2*torch.pi)
        self._extra_goals[mask, 1] = self._joint_amplitude[mask] * self._joint_phase[mask].sin()
        reward = super()._get_rewards()
        rate = torch.tensor(self.cfg.motion_acceleration_limits, device=self.device) * self.step_dt
        self.commands[:, :2] += (self._joint_motion_goals - self.commands[:, :2]).clamp(-rate, rate)
        for i, name in enumerate(("basic", "isolated_pose", "mixed", "alternating")):
            self.extras["log"][f"Joint/{name}_fraction"] = (self._joint_modes == i).float().mean()
        self.extras["log"]["Joint/speed_limit_m_s"] = torch.tensor(max(abs(v) for v in self.cfg.forward_command_range), device=self.device)
        return reward
