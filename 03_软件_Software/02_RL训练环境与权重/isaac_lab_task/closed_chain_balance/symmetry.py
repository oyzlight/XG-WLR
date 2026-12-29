"""Left-right reflection of raw WLR observations and motor commands."""

import torch


def mirror_motor_values(values):
    # Hip axes share the same signed coordinate. Wheel axes are opposite.
    mirrored = values[..., (3, 4, 5, 0, 1, 2)].clone()
    mirrored[..., 2] *= -1
    mirrored[..., 5] *= -1
    return mirrored


def mirror_observation(values):
    size = values.shape[-1]
    if size == 175:
        return mirror_observation(values.reshape(*values.shape[:-1], 5, 35)).reshape_as(values)
    if size not in (25, 31, 28, 34, 35, 41):
        raise ValueError("Unsupported WLR observation layout.")
    mirrored = values.clone()
    mirrored[..., 0] *= -1  # Angular velocity is an axial vector.
    mirrored[..., 2] *= -1
    mirrored[..., 4] *= -1  # Projected gravity is a polar vector.
    mirrored[..., 7] *= -1  # Yaw-rate command.
    mirrored[..., 9:13] = values[..., (11, 12, 9, 10)]
    mirrored[..., 13:19] = mirror_motor_values(values[..., 13:19])
    mirrored[..., 19:25] = mirror_motor_values(values[..., 19:25])
    if size in (28, 34):
        mirrored[..., 27] *= -1  # Signed left-minus-right axle fore-aft difference.
    if size in (35, 41):
        mirrored[..., 25:27] *= -1  # Differential commands.
        mirrored[..., 27:29] = values[..., (28, 27)]
        mirrored[..., 31:34] *= -1  # Length-difference and stagger errors.
    if size in (31, 34, 41):
        policy_size = size - 6
        mirrored[..., policy_size + 1] *= -1  # Body-frame lateral velocity.
        mirrored[..., policy_size + 5] *= -1  # Relative world Y displacement.
    return mirrored


def augment_wlr(obs=None, actions=None, env=None):
    augmented_obs = None
    augmented_actions = None
    if obs is not None:
        mirrored = obs.clone()
        for name, values in obs.items():
            mirrored[name] = mirror_observation(values)
        augmented_obs = torch.cat((obs, mirrored), dim=0)
    if actions is not None:
        augmented_actions = torch.cat((actions, mirror_motor_values(actions)), dim=0)
    return augmented_obs, augmented_actions
