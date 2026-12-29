"""Grounded height from encoder FK points and IMU projected DOWN direction.

All points share a body frame and use meters. O is the selected hip-axis
reference in each leg plane. This is a flat-ground, grounded-wheel estimator,
not an airborne/world-altitude sensor.
"""
from dataclasses import dataclass

import torch


@dataclass
class SupportHeights:
    o_to_axle_vertical: torch.Tensor
    o_ground: torch.Tensor
    o_midpoint_ground: torch.Tensor
    reference_ground: torch.Tensor
    valid: torch.Tensor


def estimate_support_heights(wheel_points, o_points, gravity_down, radii, reference=None, grounded=None):
    """Inputs (...,2,3), broadcastable (...,2,3), (...,3), scalar/(...,2).

    ``reference`` is a body-frame point; default is the midpoint of the O points.
    ``grounded=None`` means the caller explicitly assumes both wheels grounded.
    Invalid contact/IMU/geometry returns NaN heights and valid=False.
    """
    if wheel_points.shape[-2:] != (2, 3) or o_points.shape[-2:] != (2, 3):
        raise ValueError("Expected two wheel/O points, each with xyz coordinates.")
    norm = gravity_down.norm(dim=-1, keepdim=True)
    down = gravity_down / norm.clamp_min(1e-8)
    r = torch.as_tensor(radii, device=wheel_points.device, dtype=wheel_points.dtype)
    ref = o_points.mean(-2) if reference is None else reference
    vertical = ((wheel_points - o_points) * down.unsqueeze(-2)).sum(-1)
    support = vertical + r
    ref_height = (((wheel_points - ref.unsqueeze(-2)) * down.unsqueeze(-2)).sum(-1) + r).mean(-1)
    valid = torch.isfinite(norm.squeeze(-1)) & (norm.squeeze(-1) > 1e-8)
    valid &= torch.isfinite(support).all(-1) & torch.isfinite(ref_height)
    valid &= torch.isfinite(wheel_points).all(-1).all(-1) & torch.isfinite(o_points).all(-1).all(-1)
    valid &= (torch.ones_like(support) * r > 0).all(-1)
    if grounded is not None:
        valid &= grounded.all(-1)
    nan = torch.full_like(support, torch.nan)
    return SupportHeights(
        torch.where(valid.unsqueeze(-1), vertical, nan),
        torch.where(valid.unsqueeze(-1), support, nan),
        torch.where(valid, support.mean(-1), torch.nan),
        torch.where(valid, ref_height, torch.nan), valid,
    )
