"""Batched planar kinematics for the USD six-bar leg, in the base frame.

The two circle intersections follow the assembly branch at zero joint angles.
The loop derivatives follow the implicit circle equations used by the CAD solver.
"""

from dataclasses import dataclass
import math

import torch


def _perp(v):
    return torch.stack((-v[..., 1], v[..., 0]), dim=-1)


def _dot(a, b):
    return (a * b).sum(dim=-1)


def _rot(v, angle):
    return v * angle.cos()[..., None] + _perp(v) * angle.sin()[..., None]


def _angle(v, w):
    return torch.atan2(_dot(_perp(v), w), _dot(v, w))


class _Loop:
    def __init__(self, a, b, anchor_a, anchor_b):
        self.arm_a = anchor_a - a
        self.arm_b = anchor_b - b
        self.ra2 = _dot(self.arm_a, self.arm_a)
        self.rb2 = _dot(self.arm_b, self.arm_b)
        self.branch = _dot(_perp(b - a), self.arm_a).sign()
        if float(self.branch) == 0.0:
            raise ValueError("The reference assembly is singular")

    def anchor(self, a, b):
        delta = b - a
        distance = torch.linalg.vector_norm(delta, dim=-1)
        unit = delta / distance.clamp_min(1e-7)[..., None]
        x = (distance.square() + self.ra2 - self.rb2) / (2 * distance.clamp_min(1e-7))
        h2 = self.ra2 - x.square()
        valid = (distance > 1e-7) & (h2 > 1e-12)
        anchor = a + x[..., None] * unit + self.branch * h2.clamp_min(0).sqrt()[..., None] * _perp(unit)
        anchor = torch.where(valid[..., None], anchor, torch.nan)
        return anchor - a, anchor - b, valid

    def angle_jacobians(self, arm_a, arm_b, ja, jb):
        # Rows of the linear system are the two radius vectors at this pose.
        rhs_a = (arm_a[..., :, None] * ja).sum(dim=-2)
        rhs_b = (arm_b[..., :, None] * jb).sum(dim=-2)
        det = _dot(_perp(arm_a), arm_b)
        j_anchor = (
            _perp(arm_a)[..., :, None] * rhs_b[..., None, :]
            - _perp(arm_b)[..., :, None] * rhs_a[..., None, :]
        ) / det[..., None, None]
        da = (_perp(arm_a)[..., :, None] * (j_anchor - ja)).sum(dim=-2) / self.ra2
        db = (_perp(arm_b)[..., :, None] * (j_anchor - jb)).sum(dim=-2) / self.rb2
        return da, db


@dataclass
class LegState:
    passive_rad: torch.Tensor
    wheel_center_m: torch.Tensor
    reachable: torch.Tensor
    within_closing_limit: torch.Tensor
    passive_jacobian: torch.Tensor | None
    wheel_jacobian: torch.Tensor | None


class SixBarLeg:
    """Solve from signed output angles (A, B) in radians.

    The training USD uses output = hip motor in these signed coordinates.
    Invalid/singular circle geometry gives NaN kinematics and reachable=False.
    The USD twist limit is reported independently of geometric reachability.
    """

    def __init__(self, stage, root, side, *, device="cpu", dtype=torch.float64, wlr_frame=False):
        from pxr import Gf, UsdPhysics

        first = {"right": 3, "left": 12}[side]
        self.output_names = tuple(f"joint{i}" for i in range(first, first + 2))
        self.passive_names = tuple(f"joint{i}" for i in range(first + 2, first + 6))
        self.motor_names = tuple(f"hip_{side}_{i}" for i in (1, 2))
        self.wheel_name = f"wheel_{side}"
        if wlr_frame:
            self.output_names = tuple(f"link{i}_joint" for i in range(first, first + 2))
            self.passive_names = tuple(f"link{i}_joint" for i in range(first + 2, first + 6))
            self.motor_names = tuple(f"link{i}_joint" for i in ((1, 2) if side == "right" else (10, 11)))
            self.wheel_name = f"link{9 if side == 'right' else 18}_joint"

        def joint(name):
            if wlr_frame and name.startswith("closure_"):
                indices = {"right": {"C": 5, "D": 7}, "left": {"C": 14, "D": 16}}
                return UsdPhysics.Joint(stage.GetPrimAtPath(f"{root}/link{indices[side][name.split('_')[-1]]}/RevoluteJoint"))
            return UsdPhysics.Joint(stage.GetPrimAtPath(f"{root}/joints/{name}"))

        def frame(pos, rot):
            return Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Quatd(rot))).SetTranslateOnly(Gf.Vec3d(*pos))

        def vector(point):
            return torch.tensor(tuple(point), device=device, dtype=dtype)

        base_name = joint(self.output_names[0]).GetBody0Rel().GetTargets()[0].name
        poses = {base_name: Gf.Matrix4d(1)}
        pivots, signs = [], []
        for name in (*self.output_names, *self.passive_names, self.wheel_name):
            j = joint(name)
            parent, child = (rel.GetTargets()[0].name for rel in (j.GetBody0Rel(), j.GetBody1Rel()))
            f0 = frame(j.GetLocalPos0Attr().Get(), j.GetLocalRot0Attr().Get()) * poses[parent]
            if wlr_frame and parent == base_name:
                f0 = f0 * Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 90.0))
            f1 = frame(j.GetLocalPos1Attr().Get(), j.GetLocalRot1Attr().Get())
            poses[child] = f1.GetInverse() * f0
            if name == self.wheel_name:
                self.wheel_z = vector(f0.ExtractTranslation())[2:3]
                wheel = vector(f0.ExtractTranslation())[:2]
                break
            axis = j.GetPrim().GetAttribute("physics:axis").Get()
            direction = f0.TransformDir(Gf.Vec3d.Axis({"X": 0, "Y": 1, "Z": 2}[axis]))
            if abs(abs(direction[2]) - 1) > 1e-6:
                raise ValueError(f"{name} is not parallel to base Z")
            signs.append(math.copysign(1.0, direction[2]))
            pivots.append(vector(f0.ExtractTranslation())[:2])

        def anchors(label):
            j = joint(f"closure_{side}_{label}")
            points = [
                vector(poses[rel.GetTargets()[0].name].Transform(Gf.Vec3d(*pos.Get())))
                for rel, pos in (
                    (j.GetBody0Rel(), j.GetLocalPos0Attr()), (j.GetBody1Rel(), j.GetLocalPos1Attr()),
                )
            ]
            if float(torch.linalg.vector_norm(points[0] - points[1])) > 1e-6:
                raise ValueError(f"The zero pose does not close at {label}")
            return points[0][:2], points[1][:2]

        self.o_a, self.o_b, q, s, e, k = pivots
        c_q, c_s = anchors("C")
        d_e, d_k = anchors("D")
        self.c_loop = _Loop(s, q, c_s, c_q)
        self.d_loop = _Loop(e, k, d_e, d_k)
        self.os, self.oq, self.ok = s - self.o_a, q - self.o_b, k - self.o_b
        self.qe, self.kw = e - q, wheel - k
        self.active_signs, self.passive_signs = vector(signs[:2]), vector(signs[2:])
        self.active_directions = torch.diag(self.active_signs)
        closing = joint(f"closing_limit_{side}")
        if closing:
            limit = UsdPhysics.LimitAPI(closing.GetPrim(), "rotX")
            self.closing_low = math.radians(limit.GetLowAttr().Get())
            self.closing_high = math.radians(limit.GetHighAttr().Get())
        elif wlr_frame:
            self.closing_low, self.closing_high = -math.inf, math.inf
        else:
            raise ValueError(f"Missing closing limit for {side}")

    def forward(self, output_rad, *, jacobian=False):
        a, b = (output_rad * self.active_signs).unbind(dim=-1)
        os, oq, ok = _rot(self.os, a), _rot(self.oq, b), _rot(self.ok, b)
        s, q, k = self.o_a + os, self.o_b + oq, self.o_b + ok
        sc, qc, valid_c = self.c_loop.anchor(s, q)
        rod = _angle(self.c_loop.arm_a, sc)
        rocker = _angle(self.c_loop.arm_b, qc)
        qe = _rot(self.qe, rocker)
        ed, kd, valid_d = self.d_loop.anchor(q + qe, k)
        short_rod = _angle(self.d_loop.arm_a, ed)
        lower_leg = _angle(self.d_loop.arm_b, kd)
        kw = _rot(self.kw, lower_leg)
        wheel = torch.cat((k + kw, self.wheel_z.expand(*k.shape[:-1], 1)), dim=-1)
        rel = torch.stack((rocker - b, rod - a, short_rod - rocker, lower_leg - b), dim=-1)
        passive = torch.atan2(rel.sin(), rel.cos()) * self.passive_signs
        closing = output_rad[..., 1] - output_rad[..., 0]
        within_limit = (closing >= self.closing_low) & (closing <= self.closing_high)

        passive_jac = wheel_jac = None
        if jacobian:
            da, db = self.active_directions
            js = _perp(os)[..., :, None] * da
            jq = _perp(oq)[..., :, None] * db
            jk = _perp(ok)[..., :, None] * db
            jrod, jrocker = self.c_loop.angle_jacobians(sc, qc, js, jq)
            je = jq + _perp(qe)[..., :, None] * jrocker[..., None, :]
            jshort, jlower = self.d_loop.angle_jacobians(ed, kd, je, jk)
            jw = jk + _perp(kw)[..., :, None] * jlower[..., None, :]
            wheel_jac = torch.cat((jw, torch.zeros_like(jw[..., :1, :])), dim=-2)
            passive_jac = torch.stack((jrocker - db, jrod - da, jshort - jrocker, jlower - db), dim=-2)
            passive_jac = passive_jac * self.passive_signs[..., None]
        return LegState(passive, wheel, valid_c & valid_d, within_limit, passive_jac, wheel_jac)
