"""Compatibility adapter exposing only the migrated ordinary ground task.

Physical four-task training is implemented separately in four_mode_skills.
"""
import torch
from isaaclab.utils import configclass
from .joint_commands import WlrOHeightJointCfg, WlrOHeightJointEnv
from .four_mode_policy import TaskMode, pack_conditions, ACTOR_DIM, CRITIC_DIM


@configclass
class WlrFourModeNormalCfg(WlrOHeightJointCfg):
    observation_space = ACTOR_DIM
    state_space = CRITIC_DIM
    speed_stages = (.05,)
    forward_command_range = (-.05, .05)
    forward_error_linear_scale = .05
    available_task_modes = (int(TaskMode.NORMAL),)


class WlrFourModeNormalEnv(WlrOHeightJointEnv):
    IMPLEMENTED_TASK_MODES = (int(TaskMode.NORMAL),)

    def __init__(self, cfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._policy_mode = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self._policy_phase = torch.full_like(self._policy_mode, -1)
        self._phase_progress = torch.zeros(self.num_envs, device=self.device)
        self._jump_height_target = torch.zeros_like(self._phase_progress)

    def _reset_idx(self, env_ids):
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        if hasattr(self, "_policy_mode"):
            self._policy_mode[ids] = TaskMode.NORMAL
            self._policy_phase[ids] = -1
            self._phase_progress[ids] = 0
            self._jump_height_target[ids] = 0
        super()._reset_idx(ids)

    def task_mode_status(self):
        return {mode.name.lower(): ("ready" if int(mode) in self.IMPLEMENTED_TASK_MODES else "backend_not_implemented")
                for mode in TaskMode}

    def set_task_mode(self, mode, env_ids=None):
        try:
            selected = TaskMode[mode.upper()] if isinstance(mode, str) else TaskMode(mode)
        except (KeyError, ValueError) as exc:
            raise ValueError("Unknown task mode") from exc
        if int(selected) not in self.IMPLEMENTED_TASK_MODES:
            raise NotImplementedError(f"{selected.name} backend is not implemented; current mode was not changed")
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        self._policy_mode[ids] = selected
        self._policy_phase[ids] = -1
        self._phase_progress[ids] = 0
        self._jump_height_target[ids] = 0

    def _get_observations(self):
        legacy = super()._get_observations()
        heading = self._heading(self.robot.data.root_link_quat_w)
        conditions = pack_conditions(self._policy_mode, self._policy_phase, self._phase_progress,
                                      self._jump_height_target, self._heading_reference()-heading)
        return {"policy": torch.cat((legacy["policy"], conditions), -1),
                "critic": torch.cat((legacy["critic"], conditions), -1)}
