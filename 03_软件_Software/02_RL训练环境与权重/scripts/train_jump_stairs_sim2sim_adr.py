"""Zero-drift MuJoCo Sim2Sim + Sim2Real Armature/Contact ADR Fine-Tuning for JUMP 12cm & STAIRS DOWN 12cm.

Updates ONLY the isolated JUMP (mode=2) and STAIRS (mode=3) adapters in `ModeGainActor`:
  - JUMP   : mode_up[16:24], mode_gain[2], jump_height_up[24:32], jump_height_gain[3], jump_prepare_up, jump_prepare_gain
  - STAIRS : mode_up[24:32], mode_gain[3]
Guarantees 0.000e+00 bit-exact drift on NORMAL (mode=0) and RECOVER (mode=1)!

Randomizes real hardware DM-J4310 (1:10 planetary) / DM-H6215 rotor armature, tire friction,
contact compliance (solref), and +-10% chassis mass so both MuJoCo Sim2Sim and real hardware
achieve zero-bonk 12 cm jump landings and smooth low-tilt 3x 12 cm stair descents.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
import torch
from tensordict import TensorDict

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "deployment" / "sim2sim_export"))
sys.path.insert(0, str(ROOT / "source" / "robot_lab"))

# Import standalone policy classes without launching Isaac Sim
import importlib.util, types
PKG_DIR = ROOT / "source" / "robot_lab" / "robot_lab" / "tasks" / "direct" / "closed_chain_balance"
pkg = types.ModuleType("ccb_standalone"); pkg.__path__ = [str(PKG_DIR)]
sys.modules["ccb_standalone"] = pkg
for mod_name in ("four_mode_policy", "standing_policy"):
    spec = importlib.util.spec_from_file_location(f"ccb_standalone.{mod_name}", PKG_DIR / f"{mod_name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"ccb_standalone.{mod_name}"] = mod
    spec.loader.exec_module(mod)
StandingRefinementActorCritic = sys.modules["ccb_standalone.standing_policy"].StandingRefinementActorCritic

import run_mujoco_sim2sim as sim

SCENE_XML = ROOT / "deployment" / "sim2sim_export" / "wlr_sim2sim_scene.xml"

# Worker globals
_W_MODEL = None
_W_ACTOR = None
_W_BASE_MASS = None
_W_BASE_SOLREF = None
_W_BASE_FRIC = None
_W_HIP_ADRS = None
_W_WHEEL_ADRS = None
_W_PASSIVE_ADRS = None


def _pack_jump_vec(actor) -> np.ndarray:
    b = actor.base
    parts = [
        b.mode_up.data[16:24].reshape(-1),
        b.mode_gain.data[2].reshape(-1),
        b.jump_height_up.data[24:32].reshape(-1),  # 1.2 m (12 cm) basis index 3 -> rows 24:32
        b.jump_height_gain.data[3].reshape(-1),
        b.jump_prepare_up.data.reshape(-1),
        b.jump_prepare_gain.data.reshape(-1),
    ]
    return torch.cat(parts).detach().cpu().numpy().astype(np.float32)


def _unpack_jump_vec(actor, vec: np.ndarray):
    b = actor.base
    t = torch.from_numpy(vec.astype(np.float32))
    idx = 0
    for tensor, sl in (
        (b.mode_up.data, (slice(16, 24), slice(None))),
        (b.mode_gain.data, (2, slice(None))),
        (b.jump_height_up.data, (slice(24, 32), slice(None))),
        (b.jump_height_gain.data, (3, slice(None))),
        (b.jump_prepare_up.data, (slice(None), slice(None))),
        (b.jump_prepare_gain.data, (slice(None),)),
    ):
        sub = tensor[sl]
        n = sub.numel()
        tensor[sl] = t[idx:idx + n].reshape(sub.shape)
        idx += n


def _pack_stairs_vec(actor) -> np.ndarray:
    b = actor.base
    return torch.cat([b.mode_up.data[24:32].reshape(-1), b.mode_gain.data[3].reshape(-1)]).detach().cpu().numpy().astype(np.float32)


def _unpack_stairs_vec(actor, vec: np.ndarray):
    b = actor.base
    t = torch.from_numpy(vec.astype(np.float32))
    n1 = b.mode_up.data[24:32].numel()
    b.mode_up.data[24:32] = t[:n1].reshape(b.mode_up.data[24:32].shape)
    b.mode_gain.data[3] = t[n1:].reshape(b.mode_gain.data[3].shape)


def _init_worker(ck_path: str):
    global _W_MODEL, _W_ACTOR, _W_BASE_MASS, _W_BASE_SOLREF, _W_BASE_FRIC
    global _W_HIP_ADRS, _W_WHEEL_ADRS, _W_PASSIVE_ADRS
    torch.set_num_threads(1)
    _W_MODEL = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    _W_BASE_MASS = _W_MODEL.body_mass.copy()
    _W_BASE_SOLREF = _W_MODEL.geom_solref.copy()
    _W_BASE_FRIC = _W_MODEL.geom_friction.copy()
    _W_HIP_ADRS = [_W_MODEL.joint(n).dofadr[0] for n in ("joint1", "joint2", "joint10", "joint11")]
    _W_WHEEL_ADRS = [_W_MODEL.joint(n).dofadr[0] for n in ("joint9", "joint18")]
    _W_PASSIVE_ADRS = [_W_MODEL.joint(i).dofadr[0] for i in range(_W_MODEL.njnt)
                       if _W_MODEL.joint(i).name not in ("root_free", "joint1", "joint2", "joint10", "joint11", "joint9", "joint18")]

    saved = torch.load(ck_path, map_location="cpu", weights_only=False)
    dummy = TensorDict(dict(policy=torch.zeros(1, 186), critic=torch.zeros(1, 52)), batch_size=[1])
    pol = StandingRefinementActorCritic(
        dummy, {"policy": ["policy"], "critic": ["critic"]}, 6,
        actor_hidden_dims=[128, 64], critic_hidden_dims=[128, 64],
        activation="elu", actor_obs_normalization=True, critic_obs_normalization=True, noise_std_type="log",
    )
    pol.load_state_dict(saved["model_state_dict"])
    pol.eval()
    _W_ACTOR = pol.actor


def _apply_dr(seed: int):
    rng = np.random.default_rng(seed)
    m = _W_MODEL
    m.body_mass[:] = _W_BASE_MASS
    m.body_mass[m.body("base").id] *= rng.uniform(0.92, 1.08)
    # Realistic DM-J4310 / DM-H6215 armature DR covering both MuJoCo nominal (5e-4) and real motor inertia (1.5e-4..5e-4)
    hip_arm = rng.uniform(1.8e-4, 5.2e-4)
    whl_arm = rng.uniform(1.5e-4, 5.2e-4)
    pas_arm = rng.uniform(0.5e-4, 5.0e-4)
    for a in _W_HIP_ADRS:
        m.dof_armature[a] = hip_arm
    for a in _W_WHEEL_ADRS:
        m.dof_armature[a] = whl_arm
    for a in _W_PASSIVE_ADRS:
        m.dof_armature[a] = pas_arm
    m.geom_friction[:] = _W_BASE_FRIC
    m.geom_friction[:, 0] *= rng.uniform(0.75, 1.15)
    m.geom_solref[:] = _W_BASE_SOLREF
    m.geom_solref[:, 0] *= rng.uniform(0.85, 1.25)


def _make_ctrl(m):
    ctrl = sim.MujocoSim2SimController.__new__(sim.MujocoSim2SimController)
    ctrl.m = m
    ctrl.policy = _W_ACTOR
    ctrl.base_id = m.body("base").id
    ctrl.wheel_l_id = m.body("link18").id
    ctrl.wheel_r_id = m.body("link9").id
    ctrl.hip_jnames = ("joint10", "joint11", "joint1", "joint2")
    ctrl.motor_jnames = ("joint10", "joint11", "joint18", "joint1", "joint2", "joint9")
    ctrl.hip_qpos_adr = np.array([m.joint(n).qposadr[0] for n in ctrl.hip_jnames], dtype=np.int64)
    ctrl.motor_qvel_adr = np.array([m.joint(n).dofadr[0] for n in ctrl.motor_jnames], dtype=np.int64)
    ctrl.history = np.zeros((5, 35), dtype=np.float32)
    ctrl.last_obs_actions = np.zeros(6, dtype=np.float64)
    ctrl.filtered_act = np.zeros(6, dtype=np.float64)
    ctrl.jump_target_m = 0.12
    return ctrl


def _eval_jump_one(vec: np.ndarray, seeds: list[int]) -> tuple[float, dict]:
    _unpack_jump_vec(_W_ACTOR, vec)
    m = _W_MODEL
    d = mujoco.MjData(m)
    ctrl = _make_ctrl(m)

    scores, clears, hits_list, max_ps, end_ts = [], [], [], [], []
    for sd in seeds:
        if sd >= 0:
            _apply_dr(sd)
        else:
            m.body_mass[:] = _W_BASE_MASS
            m.geom_friction[:] = _W_BASE_FRIC
            m.geom_solref[:] = _W_BASE_SOLREF
            for i in range(m.njnt):
                if m.joint(i).name != "root_free":
                    m.dof_armature[m.joint(i).dofadr[0]] = 5e-4
        sim.reset_robot_pose(m, d)
        ctrl.reset_controller(2)
        max_wz = 0.0
        hits = 0
        max_p = 0.0
        for s in range(190):
            ctrl.step(d, 0.0, 0.0, sim.TARGET_HEIGHT)
            for _ in range(20):
                mujoco.mj_step(m, d)
                for ci in range(d.ncon):
                    g1, g2 = m.geom(d.contact[ci].geom1).name, m.geom(d.contact[ci].geom2).name
                    if ("floor" in g1 or "floor" in g2) and ("tire" not in g1 and "tire" not in g2):
                        hits += 1
                        break
            wz = min(float(d.xpos[ctrl.wheel_l_id][2]), float(d.xpos[ctrl.wheel_r_id][2])) - 0.04
            max_wz = max(max_wz, wz)
            q_ctrl = sim.quat_mul(d.xquat[ctrl.base_id], sim.FRAME_OFFSET_QUAT)
            g = sim.quat_rotate_inv(q_ctrl, np.array([0.0, 0.0, -1.0]))
            p = abs(math.degrees(math.atan2(float(g[0]), float(-g[2]))))
            max_p = max(max_p, p)
        q_ctrl = sim.quat_mul(d.xquat[ctrl.base_id], sim.FRAME_OFFSET_QUAT)
        g = sim.quat_rotate_inv(q_ctrl, np.array([0.0, 0.0, -1.0]))
        end_t = math.degrees(math.acos(max(-1.0, min(1.0, float(-g[2])))))
        end_z = float(d.xpos[ctrl.base_id][2])

        # Fitness: >= 12 cm clearance + ZERO non-tire hits + low pitch + upright landing!
        score = (
            450.0 * min(max_wz, 0.13)
            - 200.0 * max(0.0, 0.115 - max_wz)
            - (60.0 if hits > 0 else 0.0)
            - 0.35 * hits
            - 1.8 * max(0.0, max_p - 18.0)
            - 2.0 * end_t
            + (40.0 if (end_z > 0.15 and end_t < 8.0 and hits == 0) else 0.0)
            - (100.0 if end_z < 0.12 else 0.0)
        )
        scores.append(score); clears.append(max_wz * 100.0); hits_list.append(hits); max_ps.append(max_p); end_ts.append(end_t)
    return float(np.mean(scores)), {
        "clear": float(np.mean(clears)), "hits": float(np.mean(hits_list)),
        "max_p": float(np.mean(max_ps)), "end_t": float(np.mean(end_ts)),
    }


def _eval_stairs_one(vec: np.ndarray, seeds: list[int]) -> tuple[float, dict]:
    _unpack_stairs_vec(_W_ACTOR, vec)
    m = _W_MODEL
    d = mujoco.MjData(m)
    ctrl = _make_ctrl(m)

    scores, max_ts, hits_list, end_xs, end_ts = [], [], [], [], []
    for sd in seeds:
        if sd >= 0:
            _apply_dr(sd)
        else:
            m.body_mass[:] = _W_BASE_MASS
            m.geom_friction[:] = _W_BASE_FRIC
            m.geom_solref[:] = _W_BASE_SOLREF
            for i in range(m.njnt):
                if m.joint(i).name != "root_free":
                    m.dof_armature[m.joint(i).dofadr[0]] = 5e-4
        sim.reset_robot_pose(m, d, 0.0, 3.0, 0.36 + 0.172)
        ctrl.reset_controller(3)
        max_t = 0.0
        hits = 0
        for s in range(520):
            ctrl.step(d, 0.0, 0.0, sim.TARGET_HEIGHT)
            for _ in range(20):
                mujoco.mj_step(m, d)
                for ci in range(d.ncon):
                    g1, g2 = m.geom(d.contact[ci].geom1).name, m.geom(d.contact[ci].geom2).name
                    if ("floor" in g1 or "floor" in g2 or "stair" in g1 or "stair" in g2) and ("tire" not in g1 and "tire" not in g2):
                        hits += 1
                        break
            q_ctrl = sim.quat_mul(d.xquat[ctrl.base_id], sim.FRAME_OFFSET_QUAT)
            g = sim.quat_rotate_inv(q_ctrl, np.array([0.0, 0.0, -1.0]))
            t = math.degrees(math.acos(max(-1.0, min(1.0, float(-g[2])))))
            max_t = max(max_t, t)
        q_ctrl = sim.quat_mul(d.xquat[ctrl.base_id], sim.FRAME_OFFSET_QUAT)
        g = sim.quat_rotate_inv(q_ctrl, np.array([0.0, 0.0, -1.0]))
        end_t = math.degrees(math.acos(max(-1.0, min(1.0, float(-g[2])))))
        end_x = float(d.xpos[ctrl.base_id][0])
        end_z = float(d.xpos[ctrl.base_id][2])

        # Must descend ALL 3 steps onto the ground floor (end_x > 1.0, end_z < 0.22) — zero reward for stopping on top!
        descended = (end_x > 1.0) and (end_z < 0.22) and (end_z > 0.13)
        score = (
            260.0 * min(max(end_x, 0.0), 1.35)
            - 1.8 * max(0.0, max_t - 25.0)
            - 0.03 * hits
            - 1.5 * end_t
            + (120.0 if (descended and end_t < 10.0 and max_t < 45.0) else 0.0)
            - (250.0 if not descended else 0.0)
        )
        scores.append(score); max_ts.append(max_t); hits_list.append(hits); end_xs.append(end_x); end_ts.append(end_t)
    return float(np.mean(scores)), {
        "max_t": float(np.mean(max_ts)), "hits": float(np.mean(hits_list)),
        "end_x": float(np.mean(end_xs)), "end_t": float(np.mean(end_ts)),
    }


def _worker_task(args):
    mode_name, vec, seeds = args
    if mode_name == "jump":
        return _eval_jump_one(vec, seeds)
    return _eval_stairs_one(vec, seeds)


def run_es(pool, mode_name: str, init_vec: np.ndarray, iters: int, pop_pairs: int, sigma: float, lr: float):
    mu = init_vec.copy()
    best_vec = mu.copy()
    best_score, best_info = list(pool.map(_worker_task, [(mode_name, mu, [-1, 101, 202])]))[0]
    print(f"[{mode_name.upper():6s}] INIT score={best_score:+7.2f} {best_info}", flush=True)

    m_adam = np.zeros_like(mu)
    v_adam = np.zeros_like(mu)
    rng = np.random.default_rng(2026)

    for it in range(1, iters + 1):
        seeds = [-1, 1000 + it * 7, 2000 + it * 13]
        eps = rng.standard_normal((pop_pairs, len(mu))).astype(np.float32)
        tasks = []
        for k in range(pop_pairs):
            tasks.append((mode_name, mu + sigma * eps[k], seeds))
            tasks.append((mode_name, mu - sigma * eps[k], seeds))
        results = list(pool.map(_worker_task, tasks))
        scores = np.array([r[0] for r in results], dtype=np.float64)

        # Antithetic rank-shaped gradient
        pos_s = scores[0::2]
        neg_s = scores[1::2]
        diff = pos_s - neg_s
        std = float(np.std(diff))
        if std > 1e-6:
            adv = (diff / (std + 1e-8)).astype(np.float32)
            grad = (adv[:, None] * eps).mean(axis=0) / sigma
            # Adam ascent
            m_adam = 0.8 * m_adam + 0.2 * grad
            v_adam = 0.99 * v_adam + 0.01 * (grad * grad)
            m_hat = m_adam / (1.0 - 0.8 ** it)
            v_hat = v_adam / (1.0 - 0.99 ** it)
            mu = mu + lr * m_hat / (np.sqrt(v_hat) + 1e-8)

        # Evaluate center + check if any candidate beat best
        cur_s, cur_info = list(pool.map(_worker_task, [(mode_name, mu, [-1, 101, 202])]))[0]
        if cur_s > best_score:
            best_score, best_info, best_vec = cur_s, cur_info, mu.copy()
        if it % 5 == 0 or it == iters:
            print(f"[{mode_name.upper():6s}] it={it:2d}/{iters} cur={cur_s:+7.2f} best={best_score:+7.2f} {best_info}", flush=True)
    return best_vec, best_score, best_info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default="deployment/four_mode_bootstrap/model_sim2real_dr_1000ep.pt")
    ap.add_argument("--jump_iters", type=int, default=35)
    ap.add_argument("--stairs_iters", type=int, default=35)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--pop_pairs", type=int, default=12)
    args = ap.parse_args()

    ck_path = (ROOT / args.checkpoint).resolve()
    saved = torch.load(ck_path, map_location="cpu", weights_only=False)
    dummy = TensorDict(dict(policy=torch.zeros(1, 186), critic=torch.zeros(1, 52)), batch_size=[1])
    pol = StandingRefinementActorCritic(
        dummy, {"policy": ["policy"], "critic": ["critic"]}, 6,
        actor_hidden_dims=[128, 64], critic_hidden_dims=[128, 64],
        activation="elu", actor_obs_normalization=True, critic_obs_normalization=True, noise_std_type="log",
    )
    pol.load_state_dict(saved["model_state_dict"])
    pol.eval()

    # Snapshot NORMAL & RECOVER outputs to assert 0.000e+00 drift!
    test_n = torch.randn(8, 186); test_n[:, 175:179] = torch.tensor([1., 0., 0., 0.])
    test_r = torch.randn(8, 186); test_r[:, 175:179] = torch.tensor([0., 1., 0., 0.])
    with torch.inference_mode():
        ref_n = pol.actor(test_n).clone()
        ref_r = pol.actor(test_r).clone()

    t0 = time.perf_counter()
    j_info = {}
    s_info = {}
    with ProcessPoolExecutor(max_workers=args.workers, initializer=_init_worker, initargs=(str(ck_path),)) as pool:
        if args.jump_iters > 0:
            j_vec, _, j_info = run_es(pool, "jump", _pack_jump_vec(pol.actor), args.jump_iters, args.pop_pairs, sigma=0.015, lr=0.008)
            _unpack_jump_vec(pol.actor, j_vec)

        if args.stairs_iters > 0:
            # If starting stairs from a previously stalled slice, optionally seed from original backup if available
            s_init = _pack_stairs_vec(pol.actor)
            s_vec, _, s_info = run_es(pool, "stairs", s_init, args.stairs_iters, args.pop_pairs, sigma=0.035, lr=0.018)
            _unpack_stairs_vec(pol.actor, s_vec)

    with torch.inference_mode():
        drift_n = float((pol.actor(test_n) - ref_n).abs().max())
        drift_r = float((pol.actor(test_r) - ref_r).abs().max())
    print(f"DRIFT_CHECK normal={drift_n:.3e} recover={drift_r:.3e} elapsed={time.perf_counter()-t0:.1f}s", flush=True)
    assert drift_n == 0.0 and drift_r == 0.0, "Non-zero drift on NORMAL or RECOVER!"

    saved["model_state_dict"] = pol.state_dict()
    torch.save(saved, ck_path)
    print(f"SAVED_ADR_JUMP_STAIRS {ck_path} jump={j_info} stairs={s_info}", flush=True)


if __name__ == "__main__":
    main()
