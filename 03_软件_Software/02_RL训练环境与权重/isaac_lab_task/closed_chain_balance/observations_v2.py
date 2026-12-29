"""Versioned, fixed-scale observations shared by training and deployment.

Actor: five oldest-to-current 31-value frames plus 10 current conditions.
No simulator true velocity, height, position or contact is accepted here.
"""
import math
import torch

VERSION = "wlr_obs_v2_165"
FRAME_DIM = 31
HISTORY_FRAMES = 5
CONTEXT_DIM = 10
ACTOR_DIM = FRAME_DIM * HISTORY_FRAMES + CONTEXT_DIM
CRITIC_DIM = FRAME_DIM + CONTEXT_DIM + 6
HEIGHT_REFERENCE_M = .1613
GROUND, RECOVER, JUMP = 0, 1, 2
PHASE_INACTIVE = -1
FRAME_NAMES = (
    "gyro_x", "gyro_y", "gyro_z", "gravity_x", "gravity_y", "gravity_z",
    "command_vx", "command_yaw_rate", "command_height", "command_height_difference", "command_stagger",
    "hip_position_LA", "hip_position_LB", "hip_position_RA", "hip_position_RB",
    "motor_velocity_LA", "motor_velocity_LB", "motor_velocity_LW", "motor_velocity_RA", "motor_velocity_RB", "motor_velocity_RW",
    "executed_control_LA", "executed_control_LB", "executed_control_LW", "executed_control_RA", "executed_control_RB", "executed_control_RW",
    "support_height_left", "support_height_right", "actual_stagger", "estimated_vx",
)
CONTEXT_NAMES = (
    "mode_ground", "mode_recover", "mode_jump", "jump_preload", "jump_push", "jump_flight", "jump_landing",
    "jump_phase_progress", "jump_height_target", "heading_error",
)


def pack_frame(gyro, gravity, commands, hip_positions, motor_velocities,
               executed_controls, support_heights, stagger, estimated_vx):
    """Inputs use SI units; executed_controls are normalized actual targets.

    Support heights and vx are wheel-ground-constraint estimates, not absolute
    airborne measurements. A future recovery/jump adapter must define their
    handling using the task and phase; this module does not invent contacts.
    """
    command = commands.clone()
    command[..., 2] = (command[..., 2] - HEIGHT_REFERENCE_M) * 100
    command[..., 3:5] *= 100
    frame = torch.cat((gyro*.25, gravity, command, hip_positions, motor_velocities*.1,
                       executed_controls, (support_heights-HEIGHT_REFERENCE_M)*100,
                       stagger.reshape(*gyro.shape[:-1], 1)*100,
                       estimated_vx.reshape(*gyro.shape[:-1], 1)), -1)
    if frame.shape[-1] != FRAME_DIM or not torch.isfinite(frame).all():
        raise ValueError("Invalid observation-v2 frame")
    return frame.clamp(-10, 10)


def pack_context(mode, phase, progress, jump_height, heading_error):
    if not ((mode >= GROUND) & (mode <= JUMP)).all():
        raise ValueError("Unknown task mode")
    jumping = mode == JUMP
    if not torch.where(jumping, (phase >= 0) & (phase < 4), phase == PHASE_INACTIVE).all():
        raise ValueError("Jump requires one of four phases; other tasks require inactive phase")
    if not (torch.isfinite(progress) & (progress >= 0) & (progress <= 1)).all():
        raise ValueError("Invalid phase progress")
    if not (torch.isfinite(jump_height) & (jump_height >= 0)).all() or not torch.isfinite(heading_error).all():
        raise ValueError("Invalid current conditions")
    dtype = progress.dtype
    task = torch.nn.functional.one_hot(mode.long(), 3).to(dtype)
    stage = torch.nn.functional.one_hot(phase.clamp_min(0).long(), 4).to(dtype) * jumping[..., None]
    wrapped = torch.atan2(heading_error.sin(), heading_error.cos()) / math.pi
    return torch.cat((task, stage, (progress*jumping)[..., None],
                      (jump_height*jumping*10)[..., None], wrapped[..., None]), -1)


def pack_critic(frame, context, true_velocity, true_height, relative_xy):
    # Explicit privileged-only inputs; never concatenate these to the Actor.
    extra = torch.cat((true_velocity, ((true_height-HEIGHT_REFERENCE_M)*5)[..., None], relative_xy*.1), -1)
    value = torch.cat((frame, context, extra), -1)
    if value.shape[-1] != CRITIC_DIM or not torch.isfinite(value).all():
        raise ValueError("Invalid observation-v2 critic")
    return value.clamp(-10, 10)


class History:
    def __init__(self, num_envs, device):
        self.values = torch.zeros(num_envs, HISTORY_FRAMES, FRAME_DIM, device=device)
        self.valid = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self.step = None

    def reset(self, ids):
        self.valid[ids] = False

    def push(self, frame, step):
        if self.step != step:
            self.values[:] = torch.roll(self.values, -1, 1)
            self.step = step
        self.values[:, -1] = frame
        fresh = ~self.valid
        self.values[fresh] = frame[fresh, None]
        self.valid[:] = True
        return self.values.flatten(1).clone()
