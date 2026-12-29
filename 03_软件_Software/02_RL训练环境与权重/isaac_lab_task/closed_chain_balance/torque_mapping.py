"""Tree-to-motor torque mapping for the closed-chain six-bar leg.

A URDF cannot describe this leg: it is a closed chain, while URDF/PhysX
articulations are trees.  The hardware side therefore maps torques with
virtual work,

    q_tree = f(q_motor)   ->   tau_motor = (dq_tree / dq_motor)^T tau_tree

``SixBarLeg`` already returns both halves of that Jacobian:

    dq_tree / dq_output = [ I(2x2) ; passive_jacobian(4x2) ]      (6x2)

so the mapping is one matmul.  ``balance_env._apply_wheel_center_control``
applies the same identity with the wheel centre as the task,
``tau = J_wheel^T F``; this module exposes the joint-space form, which is what
a policy trained on a tree model, or an external rigid-body solver, needs.

Numeric differentiation is included as the independent check (the "力矩映射"
slide uses it to avoid deriving the loop geometry by hand); the analytic
Jacobian in ``sixbar_kinematics`` should agree to ~1e-9 in float64.
"""

from __future__ import annotations

import torch

from .sixbar_kinematics import LegState, SixBarLeg


def _shift(output_rad: torch.Tensor, column: int, delta: float) -> torch.Tensor:
    moved = output_rad.clone()
    moved[..., column] += delta
    return moved


def passive_jacobian(leg: SixBarLeg, output_rad: torch.Tensor, *, numeric: bool = False, eps: float = 1e-6) -> torch.Tensor:
    """``dq_passive / dq_output`` with shape (..., 4, 2).

    Rows follow ``leg.passive_names``; columns follow ``leg.output_names``.
    Analytic by default, central differences when ``numeric`` is set.
    """
    if not numeric:
        state = leg.forward(output_rad, jacobian=True)
        if state.passive_jacobian is None:
            raise RuntimeError("SixBarLeg returned no passive Jacobian.")
        return state.passive_jacobian

    columns = []
    for column in range(2):
        plus = leg.forward(_shift(output_rad, column, eps)).passive_rad
        minus = leg.forward(_shift(output_rad, column, -eps)).passive_rad
        columns.append((plus - minus) / (2.0 * eps))
    return torch.stack(columns, dim=-1)


def wheel_jacobian(leg: SixBarLeg, output_rad: torch.Tensor, *, numeric: bool = False, eps: float = 1e-6) -> torch.Tensor:
    """``d p_wheel / dq_output`` with shape (..., 3, 2)."""
    if not numeric:
        state = leg.forward(output_rad, jacobian=True)
        if state.wheel_jacobian is None:
            raise RuntimeError("SixBarLeg returned no wheel Jacobian.")
        return state.wheel_jacobian

    columns = []
    for column in range(2):
        plus = leg.forward(_shift(output_rad, column, eps)).wheel_center_m
        minus = leg.forward(_shift(output_rad, column, -eps)).wheel_center_m
        columns.append((plus - minus) / (2.0 * eps))
    return torch.stack(columns, dim=-1)


def tree_jacobian(leg: SixBarLeg, output_rad: torch.Tensor, *, numeric: bool = False, eps: float = 1e-6) -> torch.Tensor:
    """``dq_tree / dq_output`` with shape (..., 6, 2).

    Row order is ``leg.output_names + leg.passive_names``, i.e. the tree joint
    vector the URDF/PhysX model actually integrates.  The two leading rows are
    the identity because the output joints *are* the motor coordinates.
    """
    lead = output_rad.shape[:-1]
    identity = torch.eye(2, device=output_rad.device, dtype=output_rad.dtype).expand(*lead, 2, 2)
    passive = passive_jacobian(leg, output_rad, numeric=numeric, eps=eps)
    return torch.cat((identity, passive), dim=-2)


def map_torque(leg: SixBarLeg, tau_tree: torch.Tensor, output_rad: torch.Tensor, *, numeric: bool = False, eps: float = 1e-6) -> torch.Tensor:
    """Project tree joint torques onto the two motors: ``tau = J^T tau_tree``.

    ``tau_tree`` must have ``2 + len(leg.passive_names)`` entries in the same
    order as ``tree_jacobian``.  Torques on unactuated passive joints are
    expected to be zero on the real robot; anything the simulator leaves on
    them (implicit damping, joint friction) is folded back into the motors by
    this call, which is what keeps the two models energy-consistent.
    """
    jacobian = tree_jacobian(leg, output_rad, numeric=numeric, eps=eps)
    if tau_tree.shape[-1] != jacobian.shape[-2]:
        raise ValueError(f"Expected {jacobian.shape[-2]} tree torques, got {tau_tree.shape[-1]}.")
    return (jacobian.transpose(-1, -2) @ tau_tree.unsqueeze(-1)).squeeze(-1)


def map_force(leg: SixBarLeg, force: torch.Tensor, output_rad: torch.Tensor, *, numeric: bool = False, eps: float = 1e-6) -> torch.Tensor:
    """Motor torque holding a force at the wheel centre: ``tau = J_wheel^T F``.

    ``force`` is expressed in the leg plane frame used by ``wheel_center_m``
    (xyz, metres-consistent unit).  The constant z row of the Jacobian makes a
    vertical force component contribute nothing, which is correct for this
    planar mechanism.
    """
    jacobian = wheel_jacobian(leg, output_rad, numeric=numeric, eps=eps)
    if force.shape[-1] != jacobian.shape[-2]:
        raise ValueError(f"Expected a {jacobian.shape[-2]}-vector force, got {force.shape[-1]}.")
    return (jacobian.transpose(-1, -2) @ force.unsqueeze(-1)).squeeze(-1)


def audit(leg: SixBarLeg, output_rad: torch.Tensor, eps: float = 1e-6) -> dict[str, float]:
    """Compare analytic against numeric Jacobians; returns the worst deviations.

    A well conditioned pose should land near ``1e-9`` in float64.  Values above
    ``1e-4`` mean the pose is close to a circle-intersection singularity, where
    both branches become ill-conditioned and ``reachable`` may already be False.
    """
    analytic = wheel_jacobian(leg, output_rad, numeric=False)
    numeric = wheel_jacobian(leg, output_rad, numeric=True, eps=eps)
    analytic_p = passive_jacobian(leg, output_rad, numeric=False)
    numeric_p = passive_jacobian(leg, output_rad, numeric=True, eps=eps)
    finite = torch.isfinite(analytic).all(-1).all(-1) & torch.isfinite(numeric).all(-1).all(-1)
    wheel_error = (analytic - numeric).abs().amax(dim=(-2, -1))
    passive_error = (analytic_p - numeric_p).abs().amax(dim=(-2, -1))
    if not bool(finite.all()):
        wheel_error = torch.where(finite, wheel_error, torch.full_like(wheel_error, float("nan")))
        passive_error = torch.where(finite, passive_error, torch.full_like(passive_error, float("nan")))
    return {
        "wheel_jacobian_max_abs": float(wheel_error.nan_to_num(nan=float("inf")).max()),
        "passive_jacobian_max_abs": float(passive_error.nan_to_num(nan=float("inf")).max()),
        "finite_fraction": float(finite.float().mean()),
    }


def closure_torque_share(leg: SixBarLeg, tau_tree: torch.Tensor, output_rad: torch.Tensor, *, numeric: bool = False) -> torch.Tensor:
    """Per-term contribution of every tree torque to the two motors.

    Returns (..., 2, tree_dofs) so ``sum(-1)`` is ``map_torque``.  Useful to see
    how much of the commanded motor torque comes from the passive joints rather
    than from the two active rows.
    """
    jacobian = tree_jacobian(leg, output_rad, numeric=numeric)
    return jacobian * tau_tree.unsqueeze(-2)
