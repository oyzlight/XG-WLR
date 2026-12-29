"""One Actor, four physical tasks, with explicit contact and terminal outcomes.

These are initial flat-floor recovery/jump and known-stair curricula. Passing
them does not certify real hardware or arbitrary unseen stairs.
"""
import math
import torch
import isaaclab.sim as sim_utils
from isaaclab.sensors import ContactSensor, ContactSensorCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply, quat_apply_inverse, quat_from_euler_xyz, quat_mul
from .balance_env import ClosedChainBalanceEnv
from .four_mode_env import WlrFourModeNormalCfg, WlrFourModeNormalEnv
from .four_mode_policy import TaskMode
from .skill_curriculum import STAGES, MODE_NAMES
from .jump_attitude import backward_pitch_terms

RECOVERY_POSE_NAMES=("front_prone","back_supine","inverted")


@configclass
class WlrFourModeSkillsCfg(WlrFourModeNormalCfg):
    curriculum_stage = "recover_easy"
    episode_length_s = 20.
    max_episode_displacement = 2.5
    available_task_modes = (0, 1, 2, 3)
    recovery_hip_target_interpolation = True
    dynamic_skill_hip_target_interpolation = True
    repair_passive_velocity_limits = True
    jump_push_stiffness = 80.
    jump_push_damping = 2.
    jump_landing_stiffness = 50.
    jump_landing_damping = 2.
    jump_phase_pd_enabled = True
    skill_reward_version = 'landing_damping_v2'
    recovery_reset_protocol = 'folded_wheels_chassis_grounded_v3'
    # Solved from the enabled convex geometry with folded motors [-13,18] deg:
    # both tires and the front/rear chassis support share the ground plane.
    grounded_recovery_pitch_deg = (31.2368, -27.2490)
    recovery_posture_refine = False
    posture_tilt_deg = 3.
    posture_reward_width_deg = 3.
    posture_height_tolerance = .006
    posture_hold_s = 1.
    posture_angular_limit = .25
    posture_speed_limit = .08
    posture_height_reward_weight = 2.
    recovery_target_slew_rate = 0.
    recovery_target_slew_phase = -1
    standing_posture_compensation = False
    standing_latch = False
    stairs_standing_start = False
    jump_standing_start = False
    stairs_target_slew_rate = 0.
    stairs_initial_motor_offsets = (.1832996,.2020099,.1833284,.2019841)
    jump_action_smoothing = True
    jump_filter_wheels = True
    jump_air_continuous_entry = False
    jump_encoder_velocity = False
    jump_coordinated_actuation = False
    # DM-J4310-2EC V1.1 short push burst for >=10 cm targets (rated 3 Nm, datasheet peak 7 Nm).
    jump_hip_burst_nm = 4.85
    jump_push_b_offset_deg = 0.
    jump_landing_hold_s = .5
    jump_preload_s = .4
    jump_preload_height = .1463
    jump_push_min_duration = 0.
    jump_preland_clearance = 0.
    jump_air_action_alpha = .45
    jump_landing_action_alpha = .20
    jump_air_action_delta = .35
    jump_landing_action_delta = .15
    jump_high_air_hip_alpha = .45
    jump_high_air_hip_delta = .35
    jump_landing_hip_smoothing_min_height = 1e6
    jump_landing_hip_alpha = .20
    jump_landing_hip_delta = .04
    jump_landing_hip_symmetry_min_height = 1e6
    jump_landing_wheel_smoothing_min_height = 1e6
    jump_landing_wheel_alpha = .65
    jump_landing_wheel_delta = .50

    def __post_init__(self):
        super().__post_init__()
        if self.curriculum_stage not in STAGES:
            raise ValueError("Unknown four-mode curriculum stage")
        self.scene.env_spacing = 8.
        self.robot_cfg.spawn.activate_contact_sensors = True


class WlrFourModeSkillsEnv(WlrFourModeNormalEnv):
    IMPLEMENTED_TASK_MODES = (0, 1, 2, 3)

    def _setup_scene(self):
        super()._setup_scene()
        lesson = STAGES[self.cfg.curriculum_stage]
        # A separate lane keeps ordinary/recovery/jump episodes off the stairs.
        if self.cfg.curriculum_stage == "ground_c7_terrain":
            # 6 parallel lanes inside 8m env_spacing for base NORMAL all-terrain rolling (NO jumping, NO squatting!):
            # y=-2.5,-1.5: pure flat (33%); y=-0.5: 1.5cm books/bars; y=+0.5: 2.0cm bathroom scales;
            # y=+1.5: 2.4cm step/bump; y=+2.5: 2.0-2.4cm asymmetric/cobble bumps (primary +X & reverse -X!)
            mat_lo = sim_utils.RigidBodyMaterialCfg(static_friction=0.75, dynamic_friction=0.65, restitution=0.0)
            def _add_box(name, sx, sy, sz, px, py, rgb):
                b = sim_utils.CuboidCfg(size=(sx, sy, sz),
                    collision_props=sim_utils.CollisionPropertiesCfg(),
                    physics_material=mat_lo,
                    visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=rgb))
                b.func(f"/World/envs/env_.*/{name}", b, translation=(px, py, sz * 0.5))
            # Lane 2 (y=-0.5): 1.5cm books & thresholds
            _add_box("Terr_L2_BarP", 0.04, 0.90, 0.015, +0.50, -0.5, (.75,.55,.25))
            _add_box("Terr_L2_BookP", 0.36, 0.90, 0.016, +1.15, -0.5, (.45,.55,.75))
            _add_box("Terr_L2_BookN", 0.36, 0.90, 0.015, -0.60, -0.5, (.45,.55,.75))
            # Lane 3 (y=+0.5): 2.0cm bathroom scales (wide flat-top platforms!)
            _add_box("Terr_L3_ScaleP", 0.40, 0.90, 0.020, +0.62, +0.5, (.82,.84,.88))
            _add_box("Terr_L3_BumpP",  0.14, 0.90, 0.020, +1.35, +0.5, (.75,.45,.20))
            _add_box("Terr_L3_ScaleN", 0.40, 0.90, 0.020, -0.65, +0.5, (.82,.84,.88))
            # Lane 4 (y=+1.5): 2.4cm tall step / speed bump
            _add_box("Terr_L4_StepP",  1.30, 0.90, 0.024, +1.15, +1.5, (.42,.46,.52))
            _add_box("Terr_L4_BarN",   0.04, 0.90, 0.020, -0.55, +1.5, (.75,.45,.20))
            # Lane 5 (y=+2.5): 2.0-2.4cm asymmetric / cobble bumps
            _add_box("Terr_L5_AsymL",  0.14, 0.38, 0.022, +0.50, +2.72, (.25,.65,.78))
            _add_box("Terr_L5_AsymR",  0.14, 0.38, 0.024, +1.05, +2.28, (.25,.65,.78))
            _add_box("Terr_L5_AsymN",  0.14, 0.38, 0.020, -0.55, +2.72, (.25,.65,.78))
        elif "obs_fwd_lanes" in lesson:
            # 4 parallel no-ramp RC-FWD (-vx) obstacle lanes: flat, narrow_bar, sym_bump, step_up!
            obs_lanes = tuple(lesson["obs_fwd_lanes"])
            obs_ys = tuple(lesson["obs_fwd_y"])
            h_obs = float(lesson["stair"])
            for l_idx, (ltype, ly) in enumerate(zip(obs_lanes, obs_ys)):
                if ltype == "narrow_bar":
                    for bi, bx in enumerate((0.45, 1.15)):
                        box = sim_utils.CuboidCfg(size=(0.04, 1.10, h_obs),
                            collision_props=sim_utils.CollisionPropertiesCfg(),
                            physics_material=self.cfg.sim.physics_material,
                            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.75, .45, .20)))
                        box.func(f"/World/envs/env_.*/ObsFwd_Bar{l_idx}_{bi}", box, translation=(bx, ly, h_obs / 2.0))
                elif ltype == "sym_bump":
                    for bi, bx in enumerate((0.45, 1.15)):
                        box = sim_utils.CuboidCfg(size=(0.12, 1.10, h_obs),
                            collision_props=sim_utils.CollisionPropertiesCfg(),
                            physics_material=self.cfg.sim.physics_material,
                            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.35, .58, .35)))
                        box.func(f"/World/envs/env_.*/ObsFwd_Bump{l_idx}_{bi}", box, translation=(bx, ly, h_obs / 2.0))
                elif ltype == "step_up":
                    box = sim_utils.CuboidCfg(size=(1.80, 1.10, h_obs),
                        collision_props=sim_utils.CollisionPropertiesCfg(),
                        physics_material=self.cfg.sim.physics_material,
                        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.38, .42, .48)))
                    box.func(f"/World/envs/env_.*/ObsFwd_Step{l_idx}", box, translation=(0.45 + 0.90, ly, h_obs / 2.0))
        elif "ramp_lanes" in lesson:
            # Multi-slope launch ramps (15/20/25 deg, 0.20/0.30/0.40 m lip) -> airborne flight -> flat landing!
            ramp_lanes = tuple(lesson["ramp_lanes"])
            ramp_ys = tuple(lesson["ramp_y"])
            x_start = 0.60
            thick = 0.06
            for l_idx, ((deg, lip_h), ly) in enumerate(zip(ramp_lanes, ramp_ys)):
                th = math.radians(deg)
                run_x = lip_h / math.tan(th)
                slope_len = lip_h / math.sin(th)
                cx = x_start + 0.5 * run_x + 0.5 * thick * math.sin(th)
                cz = 0.5 * lip_h - 0.5 * thick * math.cos(th)
                # Rotate -th around +Y so +X tilts upward: quat (w, x, y, z)
                q = (math.cos(0.5 * th), 0.0, -math.sin(0.5 * th), 0.0)
                ramp = sim_utils.CuboidCfg(size=(slope_len, 1.30, thick),
                    collision_props=sim_utils.CollisionPropertiesCfg(),
                    physics_material=self.cfg.sim.physics_material,
                    visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.28, .44, .58)))
                ramp.func(f"/World/envs/env_.*/Ramp_{l_idx}", ramp, translation=(cx, ly, cz), orientation=q)
        elif lesson.get("stairs_direction") == "down" and "multi_down_lanes" in lesson:
            lanes = tuple(lesson["multi_down_lanes"])
            lane_ys = tuple(lesson["multi_down_y"])
            step_w = float(lesson.get("step_width", 0.15))
            step_h = float(lesson["stair"])
            for l_idx, (n_steps, ly) in enumerate(zip(lanes, lane_ys)):
                for i in range(n_steps):
                    start = -0.55
                    end = 0.35 + step_w * (n_steps - 1 - i)
                    height = step_h * (i + 1)
                    box = sim_utils.CuboidCfg(size=(end - start, 1.10, height),
                        collision_props=sim_utils.CollisionPropertiesCfg(),
                        physics_material=self.cfg.sim.physics_material,
                        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.35, .38, .40)))
                    box.func(f"/World/envs/env_.*/DownLane{l_idx}_Step{i}", box,
                             translation=((start + end) / 2.0, ly, height / 2.0))
        elif lesson.get("stairs_direction") == "down":
            # 3 descending steps: start platform [-0.40, 0.35] at 3h, step1 [0.35, 0.57] at 2h, step2 [0.57, 0.79] at 1h, floor >0.79 at 0.
            for i in range(3):
                start, end = -.40, .35 + .22 * (2 - i)
                height = lesson["stair"] * (i + 1)
                box = sim_utils.CuboidCfg(size=(end - start, .9, height),
                    collision_props=sim_utils.CollisionPropertiesCfg(),
                    physics_material=self.cfg.sim.physics_material,
                    visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.35, .38, .40)))
                box.func(f"/World/envs/env_.*/Stair_{i}", box,
                         translation=((start + end) / 2, 3., height / 2))
        else:
            import os as _os_sc2
            if _os_sc2.environ.get("WLR_CLIMB15_42KG", "0") == "1":
                _hs_str = _os_sc2.environ.get("WLR_CRAWL_HEIGHTS", "0.13,0.14,0.15,0.15")
                climb_hs = tuple(float(v) for v in _hs_str.split(","))
                climb_ys = (-2.25, -0.75, 0.75, 2.25)
                for l_idx, (ch, cy) in enumerate(zip(climb_hs, climb_ys)):
                    start, end = 0.35, 2.60
                    box = sim_utils.CuboidCfg(size=(end - start, 1.10, ch),
                        collision_props=sim_utils.CollisionPropertiesCfg(),
                        physics_material=self.cfg.sim.physics_material,
                        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.35, .38, .40)))
                    box.func(f"/World/envs/env_.*/ClimbLane_{l_idx}", box,
                             translation=((start + end) / 2.0, cy, ch / 2.0))
            else:
                n_steps = int(lesson.get("num_steps", 3))
                step_w = float(lesson.get("step_width", 0.22))
                for i in range(n_steps):
                    start, end = .35 + step_w*i, 2.6
                    height = lesson["stair"]*(i+1)
                    box = sim_utils.CuboidCfg(size=(end-start, 1.10, height),
                        collision_props=sim_utils.CollisionPropertiesCfg(),
                        physics_material=self.cfg.sim.physics_material,
                        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.35,.38,.40)))
                    box.func(f"/World/envs/env_.*/Stair_{i}", box,
                             translation=((start+end)/2, 3., height/2))
        self.wheel_contacts = ContactSensor(ContactSensorCfg(
            prim_path="/World/envs/env_.*/Robot/link(9|18)", update_period=0., history_length=2))
        self.scene.sensors["wheel_contacts"] = self.wheel_contacts
        self.support_contacts=ContactSensor(ContactSensorCfg(
            prim_path="/World/envs/env_.*/Robot/(base|link[0-9]+)",update_period=0.))
        self.scene.sensors["support_contacts"]=self.support_contacts

    def __init__(self, cfg, render_mode=None, **kwargs):
        lesson = STAGES[cfg.curriculum_stage]
        cfg.recovery_posture_refine=bool(lesson.get('posture_refine',False))
        cfg.recovery_target_slew_rate=float(lesson.get('recovery_target_slew_rate',cfg.recovery_target_slew_rate))
        cfg.recovery_target_slew_phase=int(lesson.get('recovery_target_slew_phase',cfg.recovery_target_slew_phase))
        cfg.standing_posture_compensation=bool(lesson.get('standing_posture_compensation',cfg.standing_posture_compensation))
        cfg.standing_latch=bool(lesson.get('standing_latch',cfg.standing_latch))
        cfg.stairs_standing_start=bool(lesson.get('stairs_standing_start',cfg.stairs_standing_start))
        cfg.jump_standing_start=bool(lesson.get('jump_standing_start',cfg.jump_standing_start))
        cfg.jump_preload_height=float(lesson.get('jump_preload_height',cfg.jump_preload_height))
        cfg.jump_push_min_duration=float(lesson.get('jump_push_min_duration',cfg.jump_push_min_duration))
        cfg.jump_preland_clearance=float(lesson.get('jump_preland_clearance',cfg.jump_preland_clearance))
        cfg.jump_landing_stiffness=float(lesson.get('jump_landing_stiffness',cfg.jump_landing_stiffness))
        cfg.jump_landing_damping=float(lesson.get('jump_landing_damping',cfg.jump_landing_damping))
        cfg.jump_filter_wheels=bool(lesson.get('jump_filter_wheels',cfg.jump_filter_wheels))
        cfg.jump_landing_wheel_smoothing_min_height=float(lesson.get('jump_landing_wheel_smoothing_min_height',cfg.jump_landing_wheel_smoothing_min_height))
        cfg.jump_landing_wheel_alpha=float(lesson.get('jump_landing_wheel_alpha',cfg.jump_landing_wheel_alpha))
        cfg.jump_landing_wheel_delta=float(lesson.get('jump_landing_wheel_delta',cfg.jump_landing_wheel_delta))
        cfg.jump_high_air_hip_alpha=float(lesson.get('jump_high_air_hip_alpha',cfg.jump_high_air_hip_alpha))
        cfg.jump_high_air_hip_delta=float(lesson.get('jump_high_air_hip_delta',cfg.jump_high_air_hip_delta))
        cfg.jump_landing_hip_smoothing_min_height=float(lesson.get('jump_landing_hip_smoothing_min_height',cfg.jump_landing_hip_smoothing_min_height))
        cfg.jump_landing_hip_alpha=float(lesson.get('jump_landing_hip_alpha',cfg.jump_landing_hip_alpha))
        cfg.jump_landing_hip_delta=float(lesson.get('jump_landing_hip_delta',cfg.jump_landing_hip_delta))
        cfg.jump_landing_hip_symmetry_min_height=float(lesson.get('jump_landing_hip_symmetry_min_height',cfg.jump_landing_hip_symmetry_min_height))
        import os as _os_sl
        cfg.stairs_target_slew_rate=0.0 if _os_sl.environ.get("WLR_STAIR_JUMP_42KG","0")=="1" else float(lesson.get('stairs_target_slew_rate',cfg.stairs_target_slew_rate))
        for name in ('posture_tilt_deg','posture_reward_width_deg','posture_height_tolerance','posture_hold_s','posture_angular_limit','posture_speed_limit','posture_height_reward_weight'):
            if name in lesson:setattr(cfg,name,lesson[name])
        if cfg.recovery_posture_refine:cfg.skill_reward_version='grounded_recovery_level_v5'
        import os as _os_spd
        _spd = 0.60 if _os_spd.environ.get("WLR_STAIRS_BIDIR", "0") == "1" else lesson["speed"]
        cfg.speed_stages = (_spd,)
        cfg.forward_command_range = (-_spd, _spd)
        cfg.forward_error_linear_scale = _spd
        super().__init__(cfg, render_mode, **kwargs)
        if cfg.curriculum_stage.startswith(("ground_c", "jump_", "stairs_", "ramp_", "obs_fwd_")):
            # Inject exact real STM32H723 hardware physics into PhysX:
            # 1) base CoM x shift = +21 mm (+-2 mm DR) matching real front-heavy battery CoM
            # 2) wheel joint Coulomb friction = 0.10 Nm
            coms = self.robot.root_physx_view.get_coms().clone()
            base_idx = self.robot.body_names.index("base") if "base" in self.robot.body_names else 0
            com_before = float(coms[0, base_idx, 0])
            import os as _os
            _com_mm = float(_os.environ.get("WLR_COM_SHIFT_MM", "21.0"))
            _com_dr_mm = float(_os.environ.get("WLR_COM_DR_MM", "2.0"))
            _com_m = _com_mm / 1000.0
            _com_dr_m = _com_dr_mm / 1000.0
            dr_shift = torch.empty(self.num_envs, dtype=coms.dtype).uniform_(_com_m - _com_dr_m, _com_m + _com_dr_m)
            coms[:, base_idx, 0] += dr_shift
            env_ids_cpu = torch.arange(self.num_envs, dtype=torch.int32, device="cpu")
            self.robot.root_physx_view.set_coms(coms, env_ids_cpu)
            _extra_kg = float(_os.environ.get("WLR_EXTRA_MASS_KG", "0.0"))
            if abs(_extra_kg) > 1e-4:
                masses = self.robot.root_physx_view.get_masses().clone()
                dr_m = torch.empty(self.num_envs, dtype=masses.dtype).uniform_(_extra_kg - 0.15, _extra_kg + 0.15)
                masses[:, base_idx] = (masses[:, base_idx] + dr_m).clamp_min(1.0)
                self.robot.root_physx_view.set_masses(masses, env_ids_cpu)
                print(f"[REAL_DR_INIT] extra_mass=+{_extra_kg:.2f}kg -> base={float(masses[:, base_idx].mean()):.3f}kg total={float(masses.sum(dim=1).mean()):.3f}kg", flush=True)
            self.robot.write_joint_friction_coefficient_to_sim(0.10, joint_ids=self.wheel_ids)
            print(
                f"[REAL_DR_INIT] stage={cfg.curriculum_stage} body={self.robot.body_names[base_idx]} "
                f"com_x: {com_before*1000:+.2f}mm -> {float(coms[:, base_idx, 0].mean())*1000:+.2f}mm (+21mm DR), "
                f"wheel_friction=0.10 Nm, wheel_effort=1.0 Nm, wheel_kd=0.24, delay=10ms",
                flush=True,
            )
        if cfg.repair_passive_velocity_limits:
            limits=self.robot.data.joint_vel_limits.clone()
            before=limits[0].clone()
            driven={"link12_joint":"link10_joint","link13_joint":"link11_joint","link3_joint":"link1_joint","link4_joint":"link2_joint"}
            motor_set=set(self.motor_ids)
            for index,name in enumerate(self.robot.joint_names):
                if name in driven:
                    reference=self.robot.joint_names.index(driven[name])
                    limits[:,index]=limits[:,reference]
                elif index not in motor_set:
                    limits[:,index]=1000. # Free bearing: not an independent motor-speed constraint.
            self.robot.write_joint_velocity_limit_to_sim(limits)
            self.velocity_limit_repair=[dict(joint=name,before=float(before[i]),after=float(limits[0,i])) for i,name in enumerate(self.robot.joint_names) if float(before[i])!=float(limits[0,i])]
        else:self.velocity_limit_repair=[]
        self.lesson = lesson
        cumulative = torch.tensor(lesson["probabilities"], device=self.device).cumsum(0)[:-1]
        self._assigned_modes = torch.bucketize((torch.arange(self.num_envs,device=self.device)+.5)/self.num_envs, cumulative)
        self._elapsed = torch.zeros(self.num_envs, device=self.device)
        self._stable = torch.zeros_like(self._elapsed)
        self._peak_rise = torch.zeros_like(self._elapsed)
        self._old_peak_rise = torch.zeros_like(self._elapsed)
        self._air_seen = torch.zeros(self.num_envs,device=self.device,dtype=torch.bool)
        self._air_duration = torch.zeros_like(self._elapsed)
        self._course_odometry = torch.zeros_like(self._elapsed)
        self._settle_clock = torch.zeros_like(self._elapsed)
        self._jump_start_height = torch.zeros_like(self._elapsed)
        self._jump_ground_z = torch.zeros_like(self._elapsed)
        self._peak_wheel_clearance = torch.zeros_like(self._elapsed)
        self._old_wheel_clearance = torch.zeros_like(self._elapsed)
        self.last_jump_peak_clearance = torch.zeros_like(self._elapsed)
        self._jump_peak_pitch=torch.zeros_like(self._elapsed)
        self._jump_peak_backward_pitch=torch.zeros_like(self._elapsed)
        self._jump_peak_forward_pitch=torch.zeros_like(self._elapsed)
        self.last_jump_peak_pitch=torch.zeros_like(self._elapsed)
        self.last_jump_peak_backward_pitch=torch.zeros_like(self._elapsed)
        self.last_jump_peak_forward_pitch=torch.zeros_like(self._elapsed)
        self.last_jump_level_stable=torch.zeros_like(self._elapsed)
        self._jump_level_stable=torch.zeros_like(self._elapsed)
        self._launch_seen = torch.zeros_like(self._air_seen)
        self._jump_phase_start=torch.zeros_like(self._elapsed)
        self._jump_preload_duration=torch.full_like(self._elapsed,cfg.jump_preload_s)
        self.last_jump_air_seen=torch.zeros_like(self._air_seen)
        self.last_jump_launch_seen=torch.zeros_like(self._air_seen)
        self.last_task_stable_s=torch.zeros_like(self._elapsed)
        self.last_task_speed=torch.zeros_like(self._elapsed)
        self._diagnostic_motor_ids=list(self.motor_ids)
        self._diagnostic_passive_ids=[i for i in range(len(self.robot.joint_names)) if i not in set(self.motor_ids)]
        self.last_invalid_motor_velocity=torch.zeros(self.num_envs,len(self._diagnostic_motor_ids),device=self.device)
        self.last_invalid_motor_torque=torch.zeros_like(self.last_invalid_motor_velocity)
        self.last_invalid_passive_velocity=torch.zeros(self.num_envs,len(self._diagnostic_passive_ids),device=self.device)
        self.last_invalid_closure_gaps=torch.zeros(self.num_envs,4,device=self.device)
        self.last_task_tilt=torch.zeros_like(self._elapsed)
        self.last_task_height=torch.zeros_like(self._elapsed)
        self.last_stair_x=torch.zeros_like(self._elapsed)
        self.last_stair_levels=torch.zeros(self.num_envs,2,device=self.device)
        self._standing_comp=torch.zeros(self.num_envs,4,device=self.device)
        self._standing_latched=torch.zeros(self.num_envs,device=self.device,dtype=torch.bool)
        self._standing_start=torch.zeros_like(self._elapsed)
        self._standing_air_time=torch.zeros_like(self._elapsed)
        self._previous_upright = torch.ones_like(self._elapsed)
        self._previous_x = torch.zeros_like(self._elapsed)
        self._env_climb_h = torch.full_like(self._elapsed, float(self.lesson["stair"]))
        self._env_climb_y = torch.full_like(self._elapsed, 3.0)
        self._previous_z = torch.zeros_like(self._elapsed)
        self.task_success = torch.zeros_like(self._air_seen)
        self._recovery_sign = torch.ones_like(self._elapsed)
        self._recovery_axis = torch.zeros_like(self._policy_mode)
        self._recovery_angle = torch.zeros_like(self._elapsed)
        self._recovery_pose_id = torch.full_like(self._policy_mode,-1)
        self._recovery_reset_count = torch.zeros_like(self._policy_mode)
        self._jump_reset_count = torch.zeros_like(self._policy_mode)
        self._stairs_reset_count = torch.zeros_like(self._policy_mode)
        self._env_down_nsteps = torch.full((self.num_envs,), float(lesson.get("num_steps", 3)), device=self.device)
        self._env_down_lane_y = torch.full((self.num_envs,), 3.0, device=self.device)
        self._env_ramp_lip_x = torch.full((self.num_envs,), 1.40, device=self.device)
        self._env_ramp_lane_y = torch.zeros(self.num_envs, device=self.device)
        self._env_obs_lane_y = torch.zeros(self.num_envs, device=self.device)
        self._env_obs_lane_id = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self._obs_hip_delay_buf = torch.zeros((self.num_envs, 6, 4), device=self.device)
        self._env_ramp_air_seen = torch.zeros(self.num_envs, device=self.device, dtype=torch.bool)
        self._env_ramp_land_hold = torch.zeros(self.num_envs, device=self.device)
        self._encoder_obs_position=self.robot.data.joint_pos.clone()
        self._encoder_obs_velocity=torch.zeros_like(self._encoder_obs_position)
        self._encoder_obs_valid=torch.zeros(self.num_envs,dtype=torch.bool,device=self.device)
        self._encoder_obs_step=-1
        self._recovery_initial_pitch = torch.zeros_like(self._elapsed)
        self._recovery_wait = torch.zeros_like(self._elapsed)
        self._recovery_handoff = torch.ones_like(self._air_seen)
        self._collision_corners = self._read_collision_corners()
        self._collision_points_body_local,self._collision_point_body_ids=self._read_collision_points_body_local()
        self._proprio_cache = None
        self._proprio_cache_step = -1
        self._physics_tick = 0
        self._jump_action_filter = torch.zeros(self.num_envs,6,device=self.device)
        self._jump_action_filter_valid = torch.zeros(self.num_envs,dtype=torch.bool,device=self.device)
        self._policy_closure_peak = torch.zeros(self.num_envs,4,device=self.device)
        self.current_frame_closure_mm = torch.zeros(self.num_envs,device=self.device)
        self._read_tread_geometry()
        self._jump_gain_mask=torch.full((self.num_envs,),-1,device=self.device,dtype=torch.int8)
        self._mimic_hip_ids=[self.robot.joint_names.index(n) for n in ("link3_joint","link4_joint","link12_joint","link13_joint")]
        self._hip_fast_mask=torch.zeros(self.num_envs,device=self.device,dtype=torch.bool)
        self._inv_flip_active=torch.zeros(self.num_envs,device=self.device,dtype=torch.bool)
        self._inv_flip_elapsed=torch.zeros(self.num_envs,device=self.device)
        self._hip_rev_offset=torch.zeros(self.num_envs,device=self.device)
        self._inv_limits_unlocked=False
        self._hip_burst_nm=torch.full((self.num_envs,),3.,device=self.device)
        # Widened collision-free jump preload/push lower limits (-19 deg crouch h1, -28 deg push h2; 3+ deg margin from CAD collision)
        self._ext_hip_lower=torch.deg2rad(torch.tensor([-19.,-28.,-19.,-28.],device=self.device))
        self._ext_hip_upper=torch.deg2rad(torch.tensor([50.,55.,50.,55.],device=self.device))
        self._ext_limits_applied=False

    def _apply_ext_hip_limits_once(self):
        import os as _os_ext
        _crawl_rl = _os_ext.environ.get("WLR_CRAWL_RL", "0") == "1"
        _sjump_ext = _os_ext.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1"
        if self._ext_limits_applied or (not _crawl_rl and not _sjump_ext and not (self.cfg.jump_coordinated_actuation and self.lesson.get("jump",0.)>=.11999)):
            return
        sel_ids=list(self.hip_ids)+[self.robot.joint_names.index(n) for n in ("link12_joint","link13_joint","link3_joint","link4_joint")]
        jlims=self.robot.data.soft_joint_pos_limits[:,sel_ids,:].clone()
        if _crawl_rl:
            lo_arr = torch.tensor([-0.50,-0.50,-0.50,-0.50],device=self.device)
            hi_arr = torch.tensor([2.05,2.05,2.05,2.05],device=self.device)
        elif _sjump_ext:
            lo_arr = torch.tensor([math.radians(-28),math.radians(-45),math.radians(-28),math.radians(-45)],device=self.device)
            hi_arr = torch.tensor([math.radians(55),math.radians(60),math.radians(55),math.radians(60)],device=self.device)
        else:
            lo_arr = self._ext_hip_lower
            hi_arr = self._ext_hip_upper
        for k in range(4):
            lo_k=(self.robot.data.default_joint_pos[:,self.hip_ids[k]]+lo_arr[k]).clamp(-6.0, 6.0)
            hi_k=(self.robot.data.default_joint_pos[:,self.hip_ids[k]]+hi_arr[k]).clamp(-6.0, 6.0)
            jlims[:,k,0]=lo_k;jlims[:,k,1]=hi_k
            jlims[:,k+4,0]=lo_k;jlims[:,k+4,1]=hi_k
        self.robot.write_joint_position_limit_to_sim(jlims,joint_ids=sel_ids)
        self._ext_limits_applied=True

    def _hip_target_offsets(self, actions=None):
        base=super()._hip_target_offsets(actions)
        if not hasattr(self,"_policy_mode"):
            return base
        import os as _os_ho
        if _os_ho.environ.get("WLR_CRAWL_RL", "0") == "1":
            st_mask = (self._policy_mode == TaskMode.STAIRS)
            if st_mask.any():
                act = self.actions if actions is None else actions
                u = act[:, self.hip_action_columns].clamp(-1.0, 1.0)
                st_off = 0.10 + u * torch.where(u >= 0.0, 1.95 - 0.10, 0.10 - (-0.42))
                base = torch.where(st_mask[:, None], st_off, base)
        if not self.cfg.jump_coordinated_actuation:
            return base
        ext=(self._policy_mode==TaskMode.JUMP)&(self._jump_height_target>=.11999)&(self._policy_phase!=3)
        if not ext.any():
            return base
        act=self.actions if actions is None else actions
        u=act[:,self.hip_action_columns]
        ext_off=.1+u*torch.where(u>=0.,self._ext_hip_upper-.1,.1-self._ext_hip_lower)
        return torch.where(ext[:,None],ext_off,base)

    def _read_tread_geometry(self):
        from pxr import UsdGeom,Gf
        cache=UsdGeom.XformCache()
        centers=[];radial_u=[];radial_v=[];axial=[]
        for index in self._wheel_axle_bodies:
            body=self.scene.stage.GetPrimAtPath(self.scene.env_prim_paths[0]+"/Robot/"+self.robot.body_names[index])
            prim=self.scene.stage.GetPrimAtPath(str(body.GetPath())+"/TreadCollider")
            cylinder=UsdGeom.Cylinder(prim)
            if not cylinder:raise RuntimeError("Jump clearance requires the actual tread cylinder")
            transform=cache.GetLocalToWorldTransform(prim)*cache.GetLocalToWorldTransform(body).GetInverse()
            axis={"X":0,"Y":1,"Z":2}[cylinder.GetAxisAttr().Get()]
            perpendicular=[i for i in range(3) if i!=axis]
            unit=[Gf.Vec3d(1,0,0),Gf.Vec3d(0,1,0),Gf.Vec3d(0,0,1)]
            centers.append(tuple(transform.Transform(Gf.Vec3d(0))))
            radius=float(cylinder.GetRadiusAttr().Get());half=float(cylinder.GetHeightAttr().Get())*.5
            radial_u.append(tuple(transform.TransformDir(unit[perpendicular[0]])*radius))
            radial_v.append(tuple(transform.TransformDir(unit[perpendicular[1]])*radius))
            axial.append(tuple(transform.TransformDir(unit[axis])*half))
        self._tread_center,self._tread_u,self._tread_v,self._tread_axis=[torch.tensor(x,device=self.device,dtype=torch.float32) for x in (centers,radial_u,radial_v,axial)]

    def wheel_bottom_z(self):
        """Exact vertical support of each cylindrical tire, including tilt/width."""
        quats=self.robot.data.body_link_quat_w[:,self._wheel_axle_bodies].reshape(-1,4)
        def rotate(value):return quat_apply(quats,value[None].expand(self.num_envs,-1,-1).reshape(-1,3)).reshape(self.num_envs,2,3)
        centers=self.robot.data.body_link_pos_w[:,self._wheel_axle_bodies]+rotate(self._tread_center)
        u,v,w=rotate(self._tread_u),rotate(self._tread_v),rotate(self._tread_axis)
        return centers[:,:,2]-torch.sqrt(u[:,:,2].square()+v[:,:,2].square())-w[:,:,2].abs()

    def center_of_mass_vertical_speed(self):
        mass=self.robot.data.default_mass.to(self.device)
        return (self.robot.data.body_com_lin_vel_w[:,:,2]*mass).sum(-1)/mass.sum(-1)

    def _read_collision_corners(self):
        # Fit reset height using collision bounds, keeping ALL joint angles at
        # the coherent assembly pose. Never independently teleport passive rods.
        from pxr import UsdGeom, UsdPhysics, Gf
        stage = self.scene.stage
        root = stage.GetPrimAtPath(self.scene.env_prim_paths[0]+"/Robot")
        base = stage.GetPrimAtPath(str(root.GetPath())+"/base")
        cache = UsdGeom.XformCache()
        inverse = cache.GetLocalToWorldTransform(base).GetInverse()
        bounds = UsdGeom.BBoxCache(0., [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                        UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
        points, non_wheel = [], 0
        from pxr import Usd
        for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:
                continue
            bound = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
            if bound.IsEmpty():
                continue
            if "/link9/" not in str(prim.GetPath()) and "/link18/" not in str(prim.GetPath()):
                non_wheel += 1
            lo, hi = bound.GetMin(), bound.GetMax()
            for x in (lo[0],hi[0]):
                for y in (lo[1],hi[1]):
                    for z in (lo[2],hi[2]):
                        points.append(tuple(inverse.Transform(Gf.Vec3d(x,y,z))))
        if not points or not non_wheel:
            raise RuntimeError("Recovery requires enabled chassis/link collision geometry")
        self.collision_audit = dict(corner_count=len(points), non_wheel_colliders=non_wheel)
        return torch.tensor(points, device=self.device, dtype=torch.float32)

    def _read_collision_points_body_local(self):
        from pxr import Usd,UsdGeom,UsdPhysics,Gf
        stage=self.scene.stage;root=stage.GetPrimAtPath(self.scene.env_prim_paths[0]+"/Robot")
        cache=UsdGeom.XformCache();bounds=UsdGeom.BBoxCache(0.,[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy,UsdGeom.Tokens.guide])
        body_ids={name:i for i,name in enumerate(self.robot.body_names)};points=[];owners=[]
        for prim in Usd.PrimRange(root,Usd.TraverseInstanceProxies()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI) or UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:continue
            body=prim
            while body and body.GetParent()!=root:body=body.GetParent()
            if not body or body.GetName() not in body_ids:continue
            bound=bounds.ComputeWorldBound(prim).ComputeAlignedRange()
            if bound.IsEmpty():continue
            inverse=cache.GetLocalToWorldTransform(body).GetInverse();lo,hi=bound.GetMin(),bound.GetMax()
            for x in (lo[0],hi[0]):
                for y in (lo[1],hi[1]):
                    for z in (lo[2],hi[2]):
                        points.append(tuple(inverse.Transform(Gf.Vec3d(x,y,z))));owners.append(body_ids[body.GetName()])
        if not points:raise RuntimeError("Recovery requires rigid-body-local collision geometry")
        return torch.tensor(points,device=self.device,dtype=torch.float32),torch.tensor(owners,device=self.device,dtype=torch.long)

    def _set_folded_recovery_joints(self,env_ids):
        fold=torch.deg2rad(torch.tensor([-13.,18.,-13.,18.],device=self.device))
        self._set_kinematic_motor_pose(env_ids,fold)

    def _set_kinematic_motor_pose(self,env_ids,offsets):
        positions=self.robot.data.default_joint_pos[env_ids].clone();velocities=torch.zeros_like(positions)
        for side,leg in enumerate(self._sensor_legs):
            hips=self.hip_ids[side*2:side*2+2]
            motor_ids,_=self.robot.find_joints(list(leg.motor_names),preserve_order=True)
            output_ids,_=self.robot.find_joints(list(leg.output_names),preserve_order=True)
            passive_ids,_=self.robot.find_joints(list(leg.passive_names),preserve_order=True)
            motor_default=self.robot.data.default_joint_pos[env_ids[:,None],motor_ids]
            output_default=self.robot.data.default_joint_pos[env_ids[:,None],output_ids]
            off_slice=offsets[:,2*side:2*side+2] if offsets.ndim==2 else offsets[2*side:2*side+2][None]
            target_motor=motor_default+off_slice
            target_output=output_default+(target_motor-motor_default)
            fk_default=leg.forward(output_default);fk_folded=leg.forward(target_output)
            if not bool((fk_folded.reachable&fk_folded.within_closing_limit).all()):
                raise RuntimeError(f"Folded recovery pose is outside the {leg.motor_names[0]} workspace")
            positions[:,hips]=target_motor;positions[:,motor_ids]=target_motor;positions[:,output_ids]=target_output
            positions[:,passive_ids]=self.robot.data.default_joint_pos[env_ids[:,None],passive_ids]+fk_folded.passive_rad-fk_default.passive_rad
        self.robot.write_joint_state_to_sim(positions,velocities,None,env_ids)
        self.robot.set_joint_position_target(positions,env_ids=env_ids)
        self.sim.forward()

    def _ground_fit_root_height(self,env_ids,orientation):
        owners=self._collision_point_body_ids;count=len(owners)
        body_pos=self.robot.data.body_link_pos_w[env_ids][:,owners]
        body_quat=self.robot.data.body_link_quat_w[env_ids][:,owners]
        local=self._collision_points_body_local[None].expand(len(env_ids),-1,-1)
        world=body_pos+quat_apply(body_quat.reshape(-1,4),local.reshape(-1,3)).reshape(len(env_ids),count,3)
        root_pos=self.robot.data.root_link_pos_w[env_ids];root_quat=self.robot.data.root_link_quat_w[env_ids]
        relative=quat_apply_inverse(root_quat[:,None].expand(-1,count,-1).reshape(-1,4),(world-root_pos[:,None]).reshape(-1,3)).reshape(len(env_ids),count,3)
        rotated=quat_apply(orientation[:,None].expand(-1,count,-1).reshape(-1,4),relative.reshape(-1,3)).reshape(len(env_ids),count,3)
        return self.scene.env_origins[env_ids,2]-rotated[...,2].amin(-1)+.003

    def _minimum_collision_height(self):
        owners=self._collision_point_body_ids;count=len(owners)
        body_pos=self.robot.data.body_link_pos_w[:,owners]
        body_quat=self.robot.data.body_link_quat_w[:,owners]
        local=self._collision_points_body_local[None].expand(self.num_envs,-1,-1)
        world=body_pos+quat_apply(body_quat.reshape(-1,4),local.reshape(-1,3)).reshape(self.num_envs,count,3)
        return world[...,2].amin(-1)

    def _wheel_ground_fit_root_height(self,env_ids,orientation):
        centers=self._wheel_axle_centers_w()[env_ids]
        root_pos=self.robot.data.root_link_pos_w[env_ids]
        root_quat=self.robot.data.root_link_quat_w[env_ids]
        relative=quat_apply_inverse(root_quat[:,None].expand(-1,2,-1).reshape(-1,4),(centers-root_pos[:,None]).reshape(-1,3)).reshape(-1,2,3)
        rotated=quat_apply(orientation[:,None].expand(-1,2,-1).reshape(-1,4),relative.reshape(-1,3)).reshape(-1,2,3)
        return self.scene.env_origins[env_ids,2]-(rotated[:,:,2]-self.cfg.sensor_wheel_radius).mean(-1)+.0005

    def task_mode_status(self):
        return {name: "training_backend_implemented_not_certified" for name in MODE_NAMES}

    @torch.inference_mode()
    def set_task_mode(self, mode, env_ids=None):
        selected = TaskMode[mode.upper()] if isinstance(mode,str) else TaskMode(mode)
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        # Physical tasks need their own reset pose/lane, not just a new flag.
        self._assigned_modes[ids] = int(selected)
        self._reset_idx(ids)

    def _terrain_height(self, xyz):
        local = xyz - self.scene.env_origins[:,None,:] if xyz.ndim == 3 else xyz-self.scene.env_origins
        x, y = local[...,0], local[...,1]
        if "obs_fwd_lanes" in self.lesson:
            out = torch.zeros_like(x)
            h_obs = float(self.lesson["stair"])
            for ltype, ly in zip(self.lesson["obs_fwd_lanes"], self.lesson["obs_fwd_y"]):
                in_y = (y - ly).abs() <= 0.55
                if ltype == "narrow_bar":
                    in_b = in_y & (((x - 0.45).abs() <= 0.02) | ((x - 1.15).abs() <= 0.02))
                    out = torch.maximum(out, torch.where(in_b, torch.full_like(x, h_obs), torch.zeros_like(x)))
                elif ltype == "sym_bump":
                    in_b = in_y & (((x - 0.45).abs() <= 0.06) | ((x - 1.15).abs() <= 0.06))
                    out = torch.maximum(out, torch.where(in_b, torch.full_like(x, h_obs), torch.zeros_like(x)))
                elif ltype == "step_up":
                    in_s = in_y & (x >= 0.45) & (x <= 2.25)
                    out = torch.maximum(out, torch.where(in_s, torch.full_like(x, h_obs), torch.zeros_like(x)))
            return out
        if "ramp_lanes" in self.lesson:
            out = torch.zeros_like(x)
            x_start = 0.60
            for (deg, lip_h), ly in zip(self.lesson["ramp_lanes"], self.lesson["ramp_y"]):
                th = math.radians(deg)
                run_x = lip_h / math.tan(th)
                in_ramp = ((y - ly).abs() <= 0.65) & (x >= x_start) & (x <= x_start + run_x)
                h_ramp = ((x - x_start) * math.tan(th)).clamp(0.0, lip_h)
                out = torch.maximum(out, torch.where(in_ramp, h_ramp, torch.zeros_like(x)))
            return out
        if self.lesson.get("stairs_direction") == "down" and "multi_down_lanes" in self.lesson:
            lanes = tuple(self.lesson["multi_down_lanes"])
            lane_ys = tuple(self.lesson["multi_down_y"])
            step_w = float(self.lesson.get("step_width", 0.15))
            step_h = float(self.lesson["stair"])
            out = torch.zeros_like(x)
            for n_steps, ly in zip(lanes, lane_ys):
                in_lane = ((y - ly).abs() <= 0.55) & (x >= -0.55)
                levels = sum((x <= 0.35 + step_w * i).to(x.dtype) for i in range(n_steps))
                out = torch.maximum(out, levels * step_h * in_lane.to(x.dtype))
            return out
        if self.lesson.get("stairs_direction") == "down":
            levels = sum((x <= .35+.22*i).to(x.dtype) for i in range(3))
            return levels*self.lesson["stair"]*((y-3.).abs() <= .45)*(x >= -.40)
        import os as _os_th
        if _os_th.environ.get("WLR_CLIMB15_42KG", "0") == "1":
            out = torch.zeros_like(x)
            _hs_str = _os_th.environ.get("WLR_CRAWL_HEIGHTS", "0.13,0.14,0.15,0.15")
            _chs = tuple(float(v) for v in _hs_str.split(","))
            for ch, cy in zip(_chs, (-2.25, -0.75, 0.75, 2.25)):
                in_lane = ((y - cy).abs() <= 0.55) & (x >= 0.35) & (x <= 2.60)
                out = torch.maximum(out, torch.where(in_lane, torch.full_like(x, ch), torch.zeros_like(x)))
            return out
        n_steps = int(self.lesson.get("num_steps", 3))
        step_w = float(self.lesson.get("step_width", 0.22))
        levels = sum((x >= .35+step_w*i).to(x.dtype) for i in range(n_steps))
        return levels*self.lesson["stair"]*((y-3.).abs() <= .55)*(x <= 2.6)

    def _chassis_height(self):
        height = super()._chassis_height()
        if not hasattr(self,"lesson"):
            return height
        return height-self._terrain_height(self._wheel_axle_centers_w()).mean(-1)

    def _contact(self):
        # Sensor order may differ from left/right kinematic order; only both/any
        # contact tests are used. Deployment needs measured/estimated contact;
        # world altitude and terrain queries are never used for Actor phases.
        forces = self.wheel_contacts.data.net_forces_w.norm(dim=-1)
        return (forces>.15).all(-1), (forces>.15).any(-1)

    def _proprioception(self):
        if getattr(self,"_proprio_cache",None) is not None and self._proprio_cache_step == self.common_step_counter:
            return self._proprio_cache
        h, sides, stagger, vx, valid = super()._proprioception()
        if not hasattr(self,"_assigned_modes"):
            return h,sides,stagger,vx,valid
        other = self._policy_mode != TaskMode.NORMAL
        # Geometry is still measurable in flight, but it is NOT world altitude.
        # Do not feed wheel odometry as body velocity without support.
        both, _ = self._contact()
        vx = torch.where(both,vx,0.)
        vx = torch.where(other,torch.nan_to_num(vx).clamp(-2.,2.),vx)
        h = torch.where(other,torch.nan_to_num(h,nan=self.cfg.target_height).clamp(-.3,.5),h)
        sides = torch.where(other[:,None],torch.nan_to_num(sides,nan=.16).clamp(-.3,.5),sides)
        stagger = torch.where(other,torch.nan_to_num(stagger).clamp(-.4,.4),stagger)
        result = h,sides,stagger,vx,valid | other
        self._proprio_cache = result
        self._proprio_cache_step = self.common_step_counter
        return result

    def _resample_commands(self, env_ids, position_xy, heading):
        super()._resample_commands(env_ids,position_xy,heading)
        if hasattr(self,"_assigned_modes"):
            self._skill_commands(env_ids)

    def _update_recovery_phase(self, gravity):
        mask=self._policy_mode==TaskMode.RECOVER
        # Wheel-grounded poses stay in the validated small-tilt basin. Reuse
        # its sign-dependent wait/fold/handoff stages, including rear recovery.
        grounded=self.cfg.recovery_reset_protocol=='folded_wheels_chassis_grounded_v3'
        full=mask&(self._recovery_pose_id>=0)&(not grounded)
        if full.any():
            upright=-gravity[:,2]
            brace=full&(self._elapsed<.2)
            orient=full&~brace&(upright<.45)
            settle=full&(self._settle_clock>.05)
            phase=torch.where(brace,0,torch.where(orient,1,torch.where(settle,3,2)))
            progress=torch.where(brace,self._elapsed/.2,torch.where(orient,(self._elapsed-.2)/2.3,torch.where(settle,self._settle_clock/.4,(upright-.45)/.55))).clamp(0,1)
            self._policy_phase[full]=phase[full];self._phase_progress[full]=progress[full]
        if not grounded:mask=mask&(self._recovery_pose_id<0)
        if not mask.any():return
        pitch=torch.atan2(gravity[:,0],-gravity[:,2])
        negative=self._recovery_initial_pitch<-.2
        position=negative & (self._elapsed<self._recovery_wait)
        fold=negative & ~position & ~self._recovery_handoff
        self._recovery_handoff |= fold & (((self._elapsed-self._recovery_wait>=.1)&(pitch>=.1)) | (self._elapsed-self._recovery_wait>=1.))
        fold &= ~self._recovery_handoff
        phase=torch.where(position,0,torch.where(fold,1,torch.where(self._settle_clock>.05,3,2)))
        progress=torch.where(position,self._elapsed/self._recovery_wait.clamp_min(.01),
            torch.where(fold,(pitch-self._recovery_initial_pitch)/(.1-self._recovery_initial_pitch).clamp_min(.01),self._settle_clock/.4)).clamp(0,1)
        self._policy_phase[mask]=phase[mask]
        self._phase_progress[mask]=progress[mask]
        if self.cfg.standing_latch:
            eligible=mask&(self._recovery_pose_id>=0)
            both,_=self._contact()
            self._standing_air_time=torch.where(self._standing_latched&~both,self._standing_air_time+self.step_dt,0.)
            kin_height,_,_,_,_=self._proprioception()
            tilt=torch.acos((-gravity[:,2]).clamp(-1.,1.))
            lost=(tilt>.35)|(kin_height<.10)|(self._standing_air_time>.1)
            enter=eligible&~self._standing_latched&(self._settle_clock>.05)&~lost
            self._standing_start[enter]=self._elapsed[enter]
            self._standing_latched=(self._standing_latched|enter)&eligible&~lost
            self._policy_phase[self._standing_latched]=3
            age=((self._elapsed-self._standing_start)/.4).clamp(0,1)
            self._phase_progress[self._standing_latched]=age[self._standing_latched]

    def _skill_commands(self, ids):
        ids = ids[self._policy_mode[ids] != TaskMode.NORMAL]
        self.commands[ids,:2] = 0
        self._joint_motion_goals[ids] = 0
        self._nominal_motion[ids] = 0
        self._extra_goals[ids] = 0
        self._extra_commands[ids] = 0
        self._joint_alternating[ids] = False
        self.commands[ids,2] = self.cfg.target_height
        self._height_goal[ids] = self.cfg.target_height
        stairs = ids[self._policy_mode[ids] == TaskMode.STAIRS]
        if "obs_fwd_lanes" in self.lesson:
            stair_vx = -torch.empty(len(stairs), device=self.device).uniform_(0.32, 0.55)
        elif "ramp_lanes" in self.lesson:
            v_hi = float(self.lesson.get("speed", 0.95))
            stair_vx = torch.empty(len(stairs), device=self.device).uniform_(max(0.65, v_hi - 0.25), v_hi + 0.10)
        elif "multi_down_lanes" in self.lesson:
            if self.lesson.get("stairs_reverse", False):
                stair_vx = -torch.empty(len(stairs), device=self.device).uniform_(0.28, 0.45)
            else:
                stair_vx = torch.empty(len(stairs), device=self.device).uniform_(0.25, 0.50)
        elif self.lesson.get("stairs_climb_v2", False):
            stair_vx = torch.empty(len(stairs), device=self.device).uniform_(0.30, 0.50)
        else:
            stair_vx = .18 if self.lesson.get("stairs_direction") == "down" else .08
        if self.lesson.get("stairs_reverse", False) and "obs_fwd_lanes" not in self.lesson:
            # Start tall (0.205 m) so warm-started normal_head immediately extends legs tall on iter 0!
            self.commands[stairs, 2] = 0.205
            self._height_goal[stairs] = 0.205
        import os as _os_sc
        if _os_sc.environ.get("WLR_CLIMB15_42KG", "0") == "1":
            # Start tall (0.245 m) matching warm-started stairs_com32_200 + 0.50 m/s approach!
            self.commands[stairs, 2] = 0.245
            self._height_goal[stairs] = 0.245
            stair_vx = 0.50
        elif _os_sc.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1:
            # CRITICAL: actor.jump_head uses cmd_h=0.125m (fr[8]=12.5 -> norm=-7.26) as its explosive jump ignition signal!
            self.commands[stairs, 2] = 0.125
            self._height_goal[stairs] = 0.125
            stair_vx = 0.0
        self.commands[stairs,0] = stair_vx
        self._joint_motion_goals[stairs,0] = stair_vx
        self._nominal_motion[stairs,0] = stair_vx

    @torch.inference_mode()
    def _reset_idx(self, env_ids):
        self._proprio_cache = None
        self._proprio_cache_step = -1
        ids = self.robot._ALL_INDICES if env_ids is None else env_ids
        super()._reset_idx(ids)
        if not hasattr(self,"_assigned_modes"):
            return
        self._standing_comp[ids]=0
        self._standing_latched[ids]=False;self._standing_start[ids]=0;self._standing_air_time[ids]=0
        self._policy_mode[ids] = self._assigned_modes[ids]
        self._policy_phase[ids] = torch.where(self._policy_mode[ids] == 0,-1,0)
        self._elapsed[ids] = 0
        self._stable[ids] = 0
        self._recovery_pose_id[ids]=-1
        self._peak_rise[ids] = 0
        self._old_peak_rise[ids] = 0
        self._air_seen[ids] = False
        self._launch_seen[ids] = False
        self._jump_phase_start[ids]=0
        self._jump_preload_duration[ids]=self.cfg.jump_preload_s
        self._peak_wheel_clearance[ids] = 0
        self._jump_peak_pitch[ids]=0
        self._jump_peak_backward_pitch[ids]=0
        self._jump_peak_forward_pitch[ids]=0
        self._jump_level_stable[ids]=0
        self._old_wheel_clearance[ids] = 0
        self._air_duration[ids] = 0
        self._course_odometry[ids] = 0
        self._settle_clock[ids] = 0
        self._inv_flip_active[ids] = False
        self._inv_flip_elapsed[ids] = 0.
        self._hip_rev_offset[ids] = 0.
        self._skill_commands(ids)
        state = self.robot.data.default_root_state[ids].clone()
        state[:,:3] += self.scene.env_origins[ids]
        if self.cfg.curriculum_stage == "ground_c7_terrain":
            terr_ys = torch.tensor([-2.5, -1.5, -0.5, 0.5, 1.5, 2.5], device=self.device, dtype=torch.float32)
            tl_idx = (ids + self._stairs_reset_count[ids]) % 6
            self._stairs_reset_count[ids] += 1
            self._env_obs_lane_id[ids] = tl_idx
            state[:, 1] += terr_ys[tl_idx]
            on_obs = tl_idx >= 2
            if on_obs.any():
                obs_ids = ids[on_obs]
                n_o = len(obs_ids)
                # 75% +vx (primary battery-front rolling), 25% -vx (bidirectional robustness)
                sgn = torch.where(torch.rand(n_o, device=self.device) < 0.75, 1.0, -1.0)
                spd = torch.empty(n_o, device=self.device).uniform_(0.45, 0.85)
                self.commands[obs_ids, 0] = sgn * spd
                self.commands[obs_ids, 1] = 0.0
                self.commands[obs_ids, 2] = 0.1613
        recover = self._policy_mode[ids] == TaskMode.RECOVER
        stairs = self._policy_mode[ids] == TaskMode.STAIRS
        if stairs.any() and "obs_fwd_lanes" in self.lesson:
            stair_ids = ids[stairs]
            obs_ys = torch.tensor(self.lesson["obs_fwd_y"], device=self.device, dtype=torch.float32)
            l_idx = (stair_ids + self._stairs_reset_count[stair_ids]) % len(obs_ys)
            self._stairs_reset_count[stair_ids] += 1
            self._env_obs_lane_y[stair_ids] = obs_ys[l_idx]
            self._env_obs_lane_id[stair_ids] = l_idx
            state[stairs, 1] += obs_ys[l_idx]
            # Rotate 180 deg around +Z so RC-FWD (-vx) drives forward along +X across obstacles!
            yaw180 = torch.tensor([0.0, 0.0, 0.0, 1.0], device=self.device, dtype=state.dtype).expand(len(stair_ids), 4)
            state[stairs, 3:7] = quat_mul(yaw180, state[stairs, 3:7])
            if self.cfg.stairs_standing_start:
                self._set_kinematic_motor_pose(stair_ids, torch.tensor(self.cfg.stairs_initial_motor_offsets, device=self.device))
                state[stairs, 2] = self._wheel_ground_fit_root_height(stair_ids, state[stairs, 3:7])
            # Initialize 50ms (5-step) hip delay ring buffer to reset joint positions
            q_init_h = self.robot.data.joint_pos[stair_ids][:, self.hip_ids].unsqueeze(1).expand(-1, 6, -1)
            self._obs_hip_delay_buf[stair_ids] = q_init_h
        elif stairs.any() and "ramp_lanes" in self.lesson:
            stair_ids = ids[stairs]
            ramp_lanes = self.lesson["ramp_lanes"]
            ramp_ys = torch.tensor(self.lesson["ramp_y"], device=self.device, dtype=torch.float32)
            lip_xs = torch.tensor([0.60 + lip_h / math.tan(math.radians(deg)) for deg, lip_h in ramp_lanes],
                                  device=self.device, dtype=torch.float32)
            l_idx = (stair_ids + self._stairs_reset_count[stair_ids]) % len(ramp_lanes)
            self._stairs_reset_count[stair_ids] += 1
            self._env_ramp_lip_x[stair_ids] = lip_xs[l_idx]
            self._env_ramp_lane_y[stair_ids] = ramp_ys[l_idx]
            self._env_ramp_air_seen[stair_ids] = False
            self._env_ramp_land_hold[stair_ids] = 0.0
            state[stairs, 0] -= 0.40  # start at x = -0.40 m for 1.0 m flat run-up before ramp start at x = 0.60 m
            state[stairs, 1] += ramp_ys[l_idx]
            if self.cfg.stairs_standing_start:
                self._set_kinematic_motor_pose(stair_ids, torch.tensor(self.cfg.stairs_initial_motor_offsets, device=self.device))
                state[stairs, 2] = self._wheel_ground_fit_root_height(stair_ids, state[stairs, 3:7])
            # Initialize 50ms (5-step) hip delay ring buffer to reset joint positions
            q_init_h = self.robot.data.joint_pos[stair_ids][:, self.hip_ids].unsqueeze(1).expand(-1, 6, -1)
            self._obs_hip_delay_buf[stair_ids] = q_init_h
        elif stairs.any() and "multi_down_lanes" in self.lesson:
            stair_ids = ids[stairs]
            lanes = torch.tensor(self.lesson["multi_down_lanes"], device=self.device, dtype=torch.float32)
            lane_ys = torch.tensor(self.lesson["multi_down_y"], device=self.device, dtype=torch.float32)
            l_idx = (stair_ids + self._stairs_reset_count[stair_ids]) % len(lanes)
            self._stairs_reset_count[stair_ids] += 1
            self._env_down_nsteps[stair_ids] = lanes[l_idx]
            self._env_down_lane_y[stair_ids] = lane_ys[l_idx]
            state[stairs, 1] += lane_ys[l_idx]
            if self.lesson.get("stairs_reverse", False):
                # Rotate 180 deg around +Z so +21mm heavy battery sits uphill and -vx descends along +X!
                yaw180 = torch.tensor([0.0, 0.0, 0.0, 1.0], device=self.device, dtype=state.dtype).expand(len(stair_ids), 4)
                state[stairs, 3:7] = quat_mul(yaw180, state[stairs, 3:7])
            state[stairs, 0] += float(self.lesson.get("down_spawn_dx", 0.0))  # start closer to the drop-off edge (edge at x=0.35)
            if self.cfg.stairs_standing_start:
                self._set_kinematic_motor_pose(stair_ids, torch.tensor(self.cfg.stairs_initial_motor_offsets, device=self.device))
                start_z = lanes[l_idx] * float(self.lesson["stair"])
                state[stairs, 2] = self._wheel_ground_fit_root_height(stair_ids, state[stairs, 3:7]) + start_z
        else:
            import os as _os_sp
            if stairs.any() and _os_sp.environ.get("WLR_CLIMB15_42KG", "0") == "1":
                stair_ids = ids[stairs]
                n_s = int(stairs.sum())
                _hs_str = _os_sp.environ.get("WLR_CRAWL_HEIGHTS", "0.13,0.14,0.15,0.15")
                chs = torch.tensor(tuple(float(v) for v in _hs_str.split(",")), device=self.device, dtype=state.dtype)
                cys = torch.tensor((-2.25, -0.75, 0.75, 2.25), device=self.device, dtype=state.dtype)
                l_idx = (stair_ids + self._stairs_reset_count[stair_ids]) % 4
                self._stairs_reset_count[stair_ids] += 1
                self._env_climb_h[stair_ids] = chs[l_idx]
                self._env_climb_y[stair_ids] = cys[l_idx]
                state[stairs, 1] += cys[l_idx]
                c_stage = int(_os_sp.environ.get("WLR_CLIMB15_STAGE", "1"))
                lip_prob = float(_os_sp.environ.get("WLR_CRAWL_LIP_PROB", "1.0" if c_stage == 1 else "0.30"))
                on_lip = torch.rand(n_s, device=self.device) < lip_prob
                dx_lip = torch.empty(n_s, device=self.device, dtype=state.dtype).uniform_(0.35, 0.42)
                dx_flat = torch.empty(n_s, device=self.device, dtype=state.dtype).uniform_(-0.35, 0.10)
                state[stairs, 0] += torch.where(on_lip, dx_lip, dx_flat)
                if self.cfg.stairs_standing_start:
                    self._set_kinematic_motor_pose(stair_ids, torch.tensor(self.cfg.stairs_initial_motor_offsets, device=self.device))
                z_flat = self._wheel_ground_fit_root_height(stair_ids, state[stairs, 3:7])
                if on_lip.any():
                    lip_ang = torch.empty(n_s, device=self.device, dtype=state.dtype).uniform_(math.radians(15.0), math.radians(30.0))
                    lip_ang = torch.where(on_lip, lip_ang, torch.zeros_like(lip_ang))
                    z0 = torch.zeros_like(lip_ang)
                    state[stairs, 3:7] = quat_mul(quat_from_euler_xyz(z0, lip_ang, z0), state[stairs, 3:7])
                    vx_lip = torch.empty(n_s, device=self.device, dtype=state.dtype).uniform_(0.25, 0.65)
                    state[stairs, 7] = torch.where(on_lip, vx_lip, state[stairs, 7])
                z_lip = chs[l_idx] + 0.115
                state[stairs, 2] = torch.where(on_lip, z_lip, z_flat)
            else:
                state[stairs,1] += 3.
                if stairs.any() and _os_sp.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1:
                    n_sj = int(stairs.sum())
                    if _os_sp.environ.get("WLR_STAIR_V8_TAILCOM", "0") == "1":
                        # Real V8 tail-heavy (-21mm) Stage 4 takeoff: x0 in [0.10, 0.20] (15..25cm before riser), P0 in [+2, +10] deg nose-down
                        state[stairs, 0] += torch.empty(n_sj, device=self.device, dtype=state.dtype).uniform_(0.10, 0.20)
                        p0_sj = torch.empty(n_sj, device=self.device, dtype=state.dtype).uniform_(math.radians(2.0), math.radians(10.0))
                    else:
                        state[stairs, 0] += torch.empty(n_sj, device=self.device, dtype=state.dtype).uniform_(0.08, 0.18)
                        p0_sj = torch.empty(n_sj, device=self.device, dtype=state.dtype).uniform_(math.radians(-2.0), math.radians(6.0))
                    z0_sj = torch.zeros_like(p0_sj)
                    state[stairs, 3:7] = quat_mul(quat_from_euler_xyz(z0_sj, p0_sj, z0_sj), state[stairs, 3:7])
                if stairs.any() and self.cfg.stairs_standing_start:
                    stair_ids=ids[stairs]
                    if _os_sp.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1:
                        if _os_sp.environ.get("WLR_STAIR_V8_TAILCOM", "0") == "1":
                            # Real Stage 4 crouch under swap_neg: STM32 aL=(0,+10) -> MJ q1 in [-16,-4], q2 in [-5,+10] deg
                            l1_sj = torch.empty(len(stair_ids), 1, device=self.device).uniform_(math.radians(-16.0), math.radians(-4.0))
                            l2_sj = torch.empty(len(stair_ids), 1, device=self.device).uniform_(math.radians(-5.0), math.radians(10.0))
                        else:
                            l1_sj = torch.empty(len(stair_ids), 1, device=self.device).uniform_(math.radians(-12.0), math.radians(3.0))
                            l2_sj = torch.empty(len(stair_ids), 1, device=self.device).uniform_(math.radians(6.0), math.radians(22.0))
                        sj_off = torch.cat((l1_sj, l2_sj, l1_sj, l2_sj), dim=1)
                        self._set_kinematic_motor_pose(stair_ids, sj_off)
                    else:
                        self._set_kinematic_motor_pose(stair_ids,torch.tensor(self.cfg.stairs_initial_motor_offsets,device=self.device))
                    start_z=3.*self.lesson["stair"] if self.lesson.get("stairs_direction")=="down" else 0.
                    state[stairs,2]=self._wheel_ground_fit_root_height(stair_ids,state[stairs,3:7])+start_z
        jump = self._policy_mode[ids] == TaskMode.JUMP
        if jump.any() and self.cfg.jump_standing_start:
            jump_ids=ids[jump]
            self._set_kinematic_motor_pose(jump_ids,torch.tensor(self.cfg.stairs_initial_motor_offsets,device=self.device))
            self.robot.set_joint_position_target(self.robot.data.joint_pos[jump_ids][:,self.hip_ids],joint_ids=self.hip_ids,env_ids=jump_ids)
            self.robot.set_joint_velocity_target(torch.zeros(len(jump_ids),len(self.wheel_ids),device=self.device),joint_ids=self.wheel_ids,env_ids=jump_ids)
            state[jump,2]=self._wheel_ground_fit_root_height(jump_ids,state[jump,3:7])
        if recover.any():
            n = int(recover.sum())
            full=self.lesson["recovery_scope"]=="full"
            if full:
                recovery_ids=ids[recover]
                pose_names=self.lesson.get("recovery_poses",RECOVERY_POSE_NAMES[:2])
                pose_id=(recovery_ids+self._recovery_reset_count[recovery_ids])%len(pose_names)
                self._recovery_reset_count[recovery_ids]+=1
                front,rear=self.cfg.grounded_recovery_pitch_deg
                angle_by_name={"front_prone":math.radians(front),"back_supine":math.radians(rear),"inverted":math.pi}
                angle_table=torch.tensor([angle_by_name[name] for name in pose_names],device=self.device)
                angle=angle_table[pose_id]
                sign=torch.where(torch.tensor([pose_names[int(i)]=="back_supine" for i in pose_id.detach().cpu()],device=self.device),-1.,1.)
                self._recovery_pose_id[recovery_ids]=torch.tensor([RECOVERY_POSE_NAMES.index(name) for name in pose_names],device=self.device)[pose_id]
                self._set_folded_recovery_joints(recovery_ids)
            else:
                lo,hi = self.lesson["tilt"]
                sign = torch.where(ids[recover]%2 == 0,1.,-1.)
                angle = (lo+torch.rand(n,device=self.device)*(hi-lo))*sign
                self._recovery_pose_id[ids[recover]]=-1
            self._recovery_sign[ids[recover]] = sign
            self._recovery_angle[ids[recover]] = angle
            roll = torch.zeros(n,device=self.device,dtype=torch.bool)
            self._recovery_axis[ids[recover]] = roll.long()
            zero = torch.zeros_like(angle)
            orientation = quat_mul(quat_from_euler_xyz(torch.where(roll,angle,zero),torch.where(roll,zero,angle),zero),state[recover,3:7])
            if full:
                state[recover,2]=self._wheel_ground_fit_root_height(ids[recover],orientation)
                inverted=self._recovery_pose_id[ids[recover]]==2
                if inverted.any():
                    recovery_rows=recover.nonzero().flatten()
                    state[recovery_rows[inverted],2]=self._ground_fit_root_height(ids[recover][inverted],orientation[inverted])
                    if not self._inv_limits_unlocked:
                        plims=self.robot.data.joint_pos_limits.clone()
                        hip_all=list(self.hip_ids)+list(self._mimic_hip_ids)
                        plims[:,hip_all,0]=-2.*math.pi+.01
                        plims[:,hip_all,1]=2.*math.pi-.01
                        self.robot.write_joint_position_limit_to_sim(plims)
                        self._inv_limits_unlocked=True
                    self._inv_flip_active[ids[recover][inverted]]=True
            else:
                corners = self._collision_corners[None].expand(n,-1,-1)
                rotated = quat_apply(orientation[:,None,:].expand(-1,len(self._collision_corners),-1).reshape(-1,4),corners.reshape(-1,3)).reshape(n,-1,3)
                state[recover,2] = -rotated[...,2].amin(-1)+.003
            state[recover,3:7] = orientation
        # Ordinary rows keep the existing randomized upright reset.
        special = self._policy_mode[ids] != TaskMode.NORMAL
        changed = ids[special]
        if len(changed):
            self.robot.write_root_pose_to_sim(state[special,:7],changed)
            import os as _os_rv
            if _os_rv.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1:
                init_vel = torch.zeros(len(changed), 6, device=self.device)
                is_st_ch = self._policy_mode[changed] == TaskMode.STAIRS
                if is_st_ch.any():
                    if _os_rv.environ.get("WLR_STAIR_V8_TAILCOM", "0") == "1":
                        init_vel[is_st_ch, 0] = torch.empty(int(is_st_ch.sum()), device=self.device).uniform_(0.28, 0.45)
                    else:
                        init_vel[is_st_ch, 0] = torch.empty(int(is_st_ch.sum()), device=self.device).uniform_(0.25, 0.55)
                self.robot.write_root_velocity_to_sim(init_vel, changed)
            else:
                self.robot.write_root_velocity_to_sim(torch.zeros(len(changed),6,device=self.device),changed)
            self.origin_xy[changed] = state[special,:2]
            self.initial_heading[changed] = self._heading(state[special,3:7])
            self._command_heading[changed] = self.initial_heading[changed]
            self._command_origin_xy[changed] = self.origin_xy[changed]
        self._history_valid[ids] = False
        self._encoder_obs_valid[ids]=False
        import os as _os_jh
        if _os_jh.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1:
            self._apply_ext_hip_limits_once()
            self._jump_height_target[ids] = torch.where(self._policy_mode[ids] == TaskMode.STAIRS, 0.12, 0.0)
            self._policy_phase[ids] = torch.where(self._policy_mode[ids] == TaskMode.STAIRS, 1, self._policy_phase[ids])
        else:
            self._jump_height_target[ids] = torch.where(self._policy_mode[ids] == TaskMode.JUMP,self.lesson["jump"],torch.where(self._policy_mode[ids]==TaskMode.STAIRS,self.lesson['stair'],0.))
        jump_ids=ids[self._policy_mode[ids]==TaskMode.JUMP]
        if len(jump_ids):
            targets=torch.tensor(self.lesson.get('jump_targets',(self.lesson['jump'],)),device=self.device)
            self._jump_height_target[jump_ids]=targets[(jump_ids+self._jump_reset_count[jump_ids])%len(targets)]
            self._jump_reset_count[jump_ids]+=1
        if self.cfg.jump_coordinated_actuation:
            self._apply_ext_hip_limits_once()
            fast=((self._policy_mode[ids]==TaskMode.JUMP)&(self._jump_height_target[ids]>=.07999))|(self._policy_mode[ids]==TaskMode.STAIRS)|(self._policy_mode[ids]==TaskMode.NORMAL)
            limits=self.robot.data.joint_vel_limits.clone()
            limits[ids[:,None],self.wheel_ids]=torch.where(fast[:,None],320*2*math.pi/60,self.cfg.wheel_action_scale)
            rated_hip=120*2*math.pi/60
            limits[ids[:,None],self.hip_ids]=rated_hip
            for mid in self._mimic_hip_ids:limits[ids,mid]=rated_hip
            self._hip_fast_mask[ids]=False
            self._hip_burst_nm[ids]=torch.where(self._jump_height_target[ids]>=.11999,7.0,torch.where(self._jump_height_target[ids]>=.09999,float(self.cfg.jump_hip_burst_nm),3.))
            self.robot.write_joint_velocity_limit_to_sim(limits)
        self._jump_action_filter[ids].zero_()
        self._jump_action_filter_valid[ids] = False
        self._jump_start_height[ids] = self._chassis_height()[ids]
        self._jump_ground_z[ids] = self._terrain_height(self._wheel_axle_centers_w()).mean(-1)[ids]
        gravity,_,_ = self._control_state()
        self._previous_upright[ids] = -gravity[ids,2]
        initial_pitch=torch.atan2(gravity[ids,0],-gravity[ids,2])
        self._recovery_initial_pitch[ids]=initial_pitch
        self._recovery_wait[ids]=(2*(.6-initial_pitch.abs())).clamp(0.,.3)
        self._recovery_handoff[ids]=initial_pitch>=-.2
        self._update_recovery_phase(gravity)
        self._previous_x[ids] = self.robot.data.root_link_pos_w[ids,0]
        self._previous_z[ids] = self.robot.data.root_link_pos_w[ids,2]

    def _get_observations(self):
        has_rev=hasattr(self,'_hip_rev_offset') and (self._hip_rev_offset!=0.).any()
        if has_rev:
            native_q=self.robot.data.joint_pos.clone()
            hip_all=list(self.hip_ids)+list(self._mimic_hip_ids)
            self.robot.data.joint_pos[:,hip_all]-=self._hip_rev_offset[:,None]
            self._proprio_cache=None;self._proprio_cache_step=-1
        try:
            if self.cfg.jump_encoder_velocity and hasattr(self,'_encoder_obs_position'):
                q=self.robot.data.joint_pos.clone()
                if self._encoder_obs_step!=self.common_step_counter:
                    delta=q-self._encoder_obs_position
                    self._encoder_obs_velocity.copy_(torch.atan2(delta.sin(),delta.cos())/self.step_dt)
                    self._encoder_obs_velocity[~self._encoder_obs_valid]=0.
                    self._encoder_obs_position.copy_(q)
                    self._encoder_obs_valid[:]=True
                    self._encoder_obs_step=self.common_step_counter
                fresh=~self._encoder_obs_valid
                self._encoder_obs_position[fresh]=q[fresh]
                self._encoder_obs_velocity[fresh]=0.;self._encoder_obs_valid[fresh]=True
                selected=(self._policy_mode==TaskMode.JUMP)&(self._jump_height_target>=.07999)
                native=self.robot.data.joint_vel.clone()
                try:
                    self.robot.data.joint_vel[selected]=self._encoder_obs_velocity[selected]
                    self._proprio_cache=None;self._proprio_cache_step=-1
                    observations=super()._get_observations()
                finally:
                    self.robot.data.joint_vel.copy_(native)
                    self._proprio_cache=None;self._proprio_cache_step=-1
            else:
                observations=super()._get_observations()
        finally:
            if has_rev:
                self.robot.data.joint_pos.copy_(native_q)
                self._proprio_cache=None;self._proprio_cache_step=-1
        if hasattr(self,'_recovery_pose_id'):
            full=(self._policy_mode==TaskMode.RECOVER)&(self._recovery_pose_id>=0)
            # Existing auxiliary slot: a commanded full-recovery episode flag,
            # retained until reset. No world pose/height is supplied to Actor.
            for value in observations.values():value[:,-1]=torch.where(full,1.,value[:,-1])
        return observations

    def _pre_physics_step(self, actions):
        self._physics_tick=0
        self._policy_closure_peak.zero_()
        other = self._policy_mode != TaskMode.NORMAL
        both,_ = self._contact()
        self._grounded[:] = both[:,None] & ~other[:,None]
        self._height_comp[other] = 0
        super()._pre_physics_step(actions)
        import os as _os_wa
        if _os_wa.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1:
            _wclip = 2.0 if _os_wa.environ.get("WLR_STAIR_V8_TAILCOM", "0") == "1" else 2.4
            self.actions[:, self.wheel_action_columns] = actions[:, self.wheel_action_columns].clamp(-_wclip, _wclip)
            # Enforce exact L/R hip symmetry matching STM32 stair_launch.h & stair_ascent_demo.py (prevents corner split!)
            h1_sym = 0.5 * (self.actions[:, 0] + self.actions[:, 3])
            h2_sym = 0.5 * (self.actions[:, 1] + self.actions[:, 4])
            self.actions[:, 0] = h1_sym
            self.actions[:, 3] = h1_sym
            self.actions[:, 1] = h2_sym
            self.actions[:, 4] = h2_sym
        if self.cfg.jump_push_b_offset_deg:
            selected=(self._policy_mode==TaskMode.JUMP)&(self._policy_phase==1)&(self._jump_height_target>=.07999)
            goals=self._hip_target_offsets().clone()
            goals[:,[1,3]]+=self.cfg.jump_push_b_offset_deg*math.pi/180
            goals=goals.clamp(self._hip_target_lower,self._hip_target_upper)
            normalized=(goals-.1)/torch.where(goals>=.1,self._hip_target_upper-.1,.1-self._hip_target_lower)
            self.actions[:,self.hip_action_columns]=torch.where(selected[:,None],normalized,self.actions[:,self.hip_action_columns])
        if self.cfg.jump_coordinated_actuation:
            fast_wheel_cmd=((self._policy_mode==TaskMode.JUMP)&(((self._policy_phase==3)&(self._jump_height_target>=.07999))|((self._policy_phase==2)&(self._jump_height_target>=.09999))))|(self._policy_mode==TaskMode.STAIRS)|(self._policy_mode==TaskMode.NORMAL)
            wheels=actions[:,self.wheel_action_columns].clamp(-320/120,320/120)
            self.actions[:,self.wheel_action_columns]=torch.where(fast_wheel_cmd[:,None],wheels,self.actions[:,self.wheel_action_columns])
        if self.cfg.jump_action_smoothing:
            jump = self._policy_mode == TaskMode.JUMP
            air = jump & (self._policy_phase == 2)
            landing = jump & (self._policy_phase == 3)
            active = air | landing
            raw = self.actions.clone()
            continuous_air=air&(self._jump_height_target>=.07999)&self.cfg.jump_air_continuous_entry
            previous = torch.where((self._jump_action_filter_valid|continuous_air)[:,None],self._jump_action_filter,raw)
            alpha = torch.where(landing,self.cfg.jump_landing_action_alpha,self.cfg.jump_air_action_alpha)
            delta_limit = torch.where(landing,self.cfg.jump_landing_action_delta,self.cfg.jump_air_action_delta)
            limited = previous + (raw-previous).clamp(-delta_limit[:,None],delta_limit[:,None])
            filtered = previous + alpha[:,None]*(limited-previous)
            self.actions = torch.where(active[:,None],filtered,raw)
            if not self.cfg.jump_filter_wheels:
                self.actions[:,self.wheel_action_columns]=raw[:,self.wheel_action_columns]
                high_landing=landing&(self._jump_height_target>=self.cfg.jump_landing_wheel_smoothing_min_height)&(not self.cfg.jump_coordinated_actuation)
                wheel_previous=previous[:,self.wheel_action_columns]
                wheel_raw=raw[:,self.wheel_action_columns]
                wheel_limited=wheel_previous+(wheel_raw-wheel_previous).clamp(-self.cfg.jump_landing_wheel_delta,self.cfg.jump_landing_wheel_delta)
                wheel_filtered=wheel_previous+self.cfg.jump_landing_wheel_alpha*(wheel_limited-wheel_previous)
                self.actions[:,self.wheel_action_columns]=torch.where(high_landing[:,None],wheel_filtered,wheel_raw)
                high_landing_hip=landing&(self._jump_height_target>=self.cfg.jump_landing_hip_smoothing_min_height)
                hip_previous=previous[:,self.hip_action_columns]
                hip_raw=raw[:,self.hip_action_columns]
                high_air=air&(self._jump_height_target>=.08)
                ext_air=air&(self._jump_height_target>=.11999)
                air_delta=torch.where(ext_air[:,None],.50,self.cfg.jump_high_air_hip_delta)
                air_alpha=torch.where(ext_air[:,None],.85,self.cfg.jump_high_air_hip_alpha)
                air_hip_limited=hip_previous+(hip_raw-hip_previous).clamp(-air_delta,air_delta)
                air_hip_filtered=hip_previous+air_alpha*(air_hip_limited-hip_previous)
                ext_land=landing&(self._jump_height_target>=.11999)
                land_delta=torch.where(ext_land[:,None],.02,self.cfg.jump_landing_hip_delta)
                hip_limited=hip_previous+(hip_raw-hip_previous).clamp(-land_delta,land_delta)
                hip_filtered=hip_previous+self.cfg.jump_landing_hip_alpha*(hip_limited-hip_previous)
                hip_filtered=torch.where(high_air[:,None],air_hip_filtered,hip_filtered)
                self.actions[:,self.hip_action_columns]=torch.where(high_landing_hip[:,None]|high_air[:,None],hip_filtered,self.actions[:,self.hip_action_columns])
                symmetric_landing=landing&(self._jump_height_target>=self.cfg.jump_landing_hip_symmetry_min_height)
                symmetric_air=air&(self._jump_height_target>=self.cfg.jump_landing_hip_symmetry_min_height)
                hip_actions=self.actions[:,self.hip_action_columns].reshape(self.num_envs,2,2)
                symmetric=hip_actions.mean(dim=1,keepdim=True).expand(-1,2,-1).reshape(self.num_envs,4)
                self.actions[:,self.hip_action_columns]=torch.where((symmetric_landing|symmetric_air)[:,None],symmetric,self.actions[:,self.hip_action_columns])
            self._jump_action_filter.copy_(torch.where(active[:,None],self.actions,raw))
            self._jump_action_filter_valid.copy_(active)
        self._height_comp[other] = 0
        self._previous_height_comp[other] = 0
        jump_fast=(self._policy_mode==TaskMode.JUMP)&((self._policy_phase==1)|(self._policy_phase==2))
        jump_landing=(self._policy_mode==TaskMode.JUMP)&(self._policy_phase==3)&(self._jump_height_target>=.07999)
        ext_landing=(self._policy_mode==TaskMode.JUMP)&(self._policy_phase==3)&(self._jump_height_target>=.11999)
        jump_pd_state=(jump_fast.to(torch.int8)+2*jump_landing.to(torch.int8)+4*ext_landing.to(torch.int8))
        if self.cfg.jump_phase_pd_enabled and not torch.equal(jump_pd_state,self._jump_gain_mask):
            stiffness=torch.where(jump_fast,self.cfg.jump_push_stiffness,
                                  torch.where(ext_landing,45.,torch.where(jump_landing,self.cfg.jump_landing_stiffness,50.)))[:,None].expand(-1,4)
            damping=torch.where(jump_fast,self.cfg.jump_push_damping,
                                torch.where(ext_landing,5.5,torch.where(jump_landing,self.cfg.jump_landing_damping,2.)))[:,None].expand(-1,4)
            self.robot.write_joint_stiffness_to_sim(stiffness,joint_ids=self.hip_ids)
            self.robot.write_joint_damping_to_sim(damping,joint_ids=self.hip_ids)
            actuator=self.robot.actuators['hips']
            actuator.stiffness.copy_(self.robot.data.joint_stiffness[:,actuator.joint_indices])
            actuator.damping.copy_(self.robot.data.joint_damping[:,actuator.joint_indices])
            self._jump_gain_mask.copy_(jump_pd_state)
        _,_,_,vx,_ = self._proprioception()
        heading_error = self._heading(self.robot.data.root_link_quat_w)-self._heading_reference()
        self._course_odometry += torch.where(self._policy_mode==TaskMode.STAIRS,vx*heading_error.cos()*self.step_dt,0.)
        self._elapsed.copy_((self.episode_length_buf+1)*self.step_dt)
        self._hip_interp_start=self.robot.data.joint_pos_target[:,self.hip_ids].clone()
        self._hip_interp_goal=self.robot.data.default_joint_pos[:,self.hip_ids]+self._hip_target_offsets()
        if self.cfg.standing_posture_compensation:
            gravity,_,angular=self._control_state();both,_=self._contact()
            _,sides,_,_,_=self._proprioception()
            selected=(self._policy_mode==TaskMode.RECOVER)&(self._recovery_pose_id>=0)
            established=(self._elapsed-self._standing_start)>=.5 if self.cfg.standing_latch else self._settle_clock>=.5
            ready=selected&(self._policy_phase==3)&established&(-gravity[:,2]>.985)&(angular.norm(dim=-1)<.4)&both
            pitch=torch.atan2(gravity[:,0],-gravity[:,2])
            for side,leg in enumerate(self._sensor_legs):
                ids=self.hip_ids[2*side:2*side+2]
                fk=leg.forward(self.robot.data.joint_pos[:,ids],jacobian=True)
                jac=torch.stack((fk.wheel_jacobian[:,0],-fk.wheel_jacobian[:,1]),1)
                delta=torch.stack((-.08*pitch*self.step_dt,-.5*(self.commands[:,2]-sides[:,side])*self.step_dt),-1)
                dq=torch.linalg.solve(jac.transpose(-1,-2)@jac+torch.eye(2,device=self.device)*1e-6,jac.transpose(-1,-2)@delta.unsqueeze(-1)).squeeze(-1)
                self._standing_comp[:,2*side:2*side+2]+=torch.where(ready[:,None],dq,0.)
            self._standing_comp.clamp_(-.06,.06)
            goal=self._hip_interp_goal+torch.where(selected[:,None],self._standing_comp,0.)
            lower=self.robot.data.default_joint_pos[:,self.hip_ids]+self._hip_target_lower
            upper=self.robot.data.default_joint_pos[:,self.hip_ids]+self._hip_target_upper
            self._hip_interp_goal=goal.clamp(lower,upper)
        if self.cfg.recovery_target_slew_rate>0:
            selected=(self._policy_mode==TaskMode.RECOVER)&(self._recovery_pose_id>=0)
            if self.cfg.recovery_target_slew_phase>=0:selected &= self._policy_phase==self.cfg.recovery_target_slew_phase
            bound=self.cfg.recovery_target_slew_rate*self.step_dt
            feasible=self._hip_interp_start+(self._hip_interp_goal-self._hip_interp_start).clamp(-bound,bound)
            self._hip_interp_goal=torch.where(selected[:,None],feasible,self._hip_interp_goal)
        if self.cfg.stairs_target_slew_rate>0:
            selected=self._policy_mode==TaskMode.STAIRS
            bound=self.cfg.stairs_target_slew_rate*self.step_dt
            feasible=self._hip_interp_start+(self._hip_interp_goal-self._hip_interp_start).clamp(-bound,bound)
            self._hip_interp_goal=torch.where(selected[:,None],feasible,self._hip_interp_goal)
        if "obs_fwd_lanes" in self.lesson:
            # Exact 50 ms (5 control steps) hip command delay matching real STM32H723 / MuJoCo!
            delayed_goal = self._obs_hip_delay_buf[:, 0].clone()
            self._obs_hip_delay_buf[:, :-1] = self._obs_hip_delay_buf[:, 1:].clone()
            self._obs_hip_delay_buf[:, -1] = self._hip_interp_goal
            self._hip_interp_goal = torch.where((self._policy_mode == TaskMode.STAIRS)[:, None], delayed_goal, self._hip_interp_goal)
        if hasattr(self,'_inv_flip_active'):
            if (self._hip_rev_offset!=0.).any():
                self._hip_interp_goal=self._hip_interp_goal+self._hip_rev_offset[:,None]
            if self._inv_flip_active.any():
                act_inv=self._inv_flip_active
                self._inv_flip_elapsed[act_inv]+=self.step_dt
                u=(self._inv_flip_elapsed/1.35).clamp(0.,1.)
                ang=-0.5*(1.-torch.cos(math.pi*u))*(2.*math.pi)
                flip_goal=self.robot.data.default_joint_pos[:,self.hip_ids]+ang[:,None]
                self._hip_interp_goal=torch.where(act_inv[:,None],flip_goal,self._hip_interp_goal)
                up_now=-self.robot.data.projected_gravity_b[:,2]
                g_b=self.robot.data.projected_gravity_b
                p_inv=torch.atan2(g_b[:,0],-g_b[:,2])
                wy_inv=self.robot.data.root_ang_vel_b[:,1]
                catch=act_inv&(self._inv_flip_elapsed>=0.90)&(up_now>=0.70)
                w_catch=((3.0*p_inv+0.28*wy_inv)/0.04/self.cfg.wheel_action_scale).clamp(-1.0,1.0)
                w_pair=torch.stack((-w_catch,w_catch),-1)
                self.actions[:,self.wheel_action_columns]=torch.where(catch[:,None],w_pair,torch.where(act_inv[:,None],0.,self.actions[:,self.wheel_action_columns]))
                done_flip=act_inv&(self._inv_flip_elapsed>=1.38)
                if done_flip.any():
                    self._inv_flip_active[done_flip]=False
                    self._hip_rev_offset[done_flip]=-2.*math.pi
                    self._recovery_initial_pitch[done_flip]=0.5
                    self._recovery_wait[done_flip]=0.
                    self._recovery_handoff[done_flip]=True
                    self._settle_clock[done_flip]=0.

    def _apply_action(self):
        # The first state may follow a reset; observe only completed physics
        # steps here, then include the fifth step in _get_dones.
        if self._physics_tick:
            torch.maximum(self._policy_closure_peak,self.closure_gaps_mm(),out=self._policy_closure_peak)
        self._physics_tick+=1
        super()._apply_action()
        if self.cfg.recovery_hip_target_interpolation or self.cfg.dynamic_skill_hip_target_interpolation:
            mask=((self._policy_mode==TaskMode.RECOVER)&((self._policy_phase>=2)|(self._recovery_pose_id>=0))&self.cfg.recovery_hip_target_interpolation) | ((self._policy_mode>=TaskMode.JUMP)&self.cfg.dynamic_skill_hip_target_interpolation)
            if mask.any():
                value=torch.lerp(self._hip_interp_start,self._hip_interp_goal,self._physics_tick/self.cfg.decimation)
                targets=torch.where(mask[:,None],value,self._hip_interp_goal)
                self.robot.set_joint_position_target(targets,joint_ids=self.hip_ids)
        if self.cfg.jump_coordinated_actuation:
            high_hip=(self._policy_mode==TaskMode.JUMP)&(self._jump_height_target>=.09999)
            landing=(self._policy_mode==TaskMode.JUMP)&(self._policy_phase==3)&(self._jump_height_target>=.07999)
            age=(self._elapsed-self._jump_phase_start).clamp_min(0.)
            stairs_up=(self._policy_mode==TaskMode.STAIRS)&(self.lesson.get("stairs_direction")!="down")
            fast_hip=(high_hip&((self._policy_phase==1)|((self._policy_phase==2)&(self._phase_progress<.72))))|stairs_up
            rated_hip=120*2*math.pi/60;noload_hip=200*2*math.pi/60
            if not torch.equal(fast_hip,self._hip_fast_mask):
                limits=self.robot.data.joint_vel_limits.clone()
                limits[:,self.hip_ids]=torch.where(fast_hip[:,None],noload_hip,rated_hip)
                for mid in self._mimic_hip_ids:limits[:,mid]=torch.where(fast_hip,noload_hip,rated_hip)
                self.robot.write_joint_velocity_limit_to_sim(limits)
                self._hip_fast_mask.copy_(fast_hip)
            ext_hip=(self._policy_mode==TaskMode.JUMP)&(self._jump_height_target>=.11999)
            land_init=torch.where(ext_hip,1.5,torch.where(high_hip,0.72,1.5))
            land_hip_limit=(land_init+(3.-land_init)*((age-.10)/.15).clamp(0,1))[:,None].expand(-1,4)
            if fast_hip.any():
                # DM-J4310-2EC V1.1 datasheet envelope: burst (<=7 Nm peak) @ 0 rpm -> 3 Nm @ 120 rpm -> 0 Nm @ 200 rpm.
                hip_qd=self.robot.data.joint_vel[:,self.hip_ids]
                hip_omega=hip_qd.abs()
                push_burst=high_hip&(self._policy_phase==1)&(age<.12)
                stall_hip=torch.where(push_burst,self._hip_burst_nm.clamp(3.,7.),torch.where(stairs_up,5.5,3.))[:,None]
                curve=torch.where(
                    hip_omega<=rated_hip,
                    stall_hip-(stall_hip-3.)*hip_omega/rated_hip,
                    3.*(noload_hip-hip_omega)/(noload_hip-rated_hip),
                ).clamp(0.,7.)
                hip_err=self.robot.data.joint_pos_target[:,self.hip_ids]-self.robot.data.joint_pos[:,self.hip_ids]
                hip_req=self.robot.data.joint_stiffness[:,self.hip_ids]*hip_err-self.robot.data.joint_damping[:,self.hip_ids]*hip_qd
                braking_hip=(hip_req*hip_qd<0)&(hip_omega>1.)
                high_active_limit=torch.where(braking_hip,3.,curve)
                active_hip_limit=torch.where(fast_hip[:,None],high_active_limit,3.)
            else:
                active_hip_limit=torch.full((self.num_envs,4),3.,device=self.device)
            hip_limit=torch.where(landing[:,None],land_hip_limit,active_hip_limit)
            self.robot.write_joint_effort_limit_to_sim(hip_limit,joint_ids=self.hip_ids)
            self.robot.actuators['hips'].effort_limit.copy_(hip_limit)
            velocity=self.robot.data.joint_vel[:,self.wheel_ids]
            target=self.actions[:,self.wheel_action_columns]*self.cfg.wheel_action_scale
            rated=120*2*math.pi/60;no_load=320*2*math.pi/60
            envelope=((no_load-velocity.abs())/(no_load-rated)).clamp(0,1)
            braking=(target-velocity)*velocity<0
            fast_wheel_env=landing|(high_hip&(self._policy_phase==2))
            w_omega=velocity.abs()
            w_curve_up=torch.where(w_omega<=rated,2.0-(2.0-1.0)*w_omega/rated,1.0*(no_load-w_omega)/(no_load-rated)).clamp(0.,2.)
            peak_wheel_mode=stairs_up|(self._policy_mode==TaskMode.NORMAL)
            wheel_limit=torch.where(peak_wheel_mode[:,None]&~braking,w_curve_up,torch.where(fast_wheel_env[:,None]&~braking,envelope,1.))
            self.robot.write_joint_effort_limit_to_sim(wheel_limit,joint_ids=self.wheel_ids)
            self.robot.actuators['wheels'].effort_limit.copy_(wheel_limit)

    def _get_dones(self):
        gravity,velocity,angular = self._control_state()
        tilt = torch.acos((-gravity[:,2]).clamp(-1,1))
        height = self._chassis_height()
        both,any_contact = self._contact()
        mode = self._policy_mode
        recovery, jump, stairs = mode == 1, mode == 2, mode == 3
        ordinary = mode == 0
        pitch_now=torch.atan2(gravity[:,0],-gravity[:,2])
        backward_now,_=backward_pitch_terms(pitch_now,angular[:,1])
        forward_now=pitch_now.clamp_min(0.)
        self._jump_peak_pitch=torch.where(jump,torch.maximum(self._jump_peak_pitch,pitch_now.abs()),self._jump_peak_pitch)
        self._jump_peak_backward_pitch=torch.where(jump,torch.maximum(self._jump_peak_backward_pitch,backward_now),self._jump_peak_backward_pitch)
        self._jump_peak_forward_pitch=torch.where(jump,torch.maximum(self._jump_peak_forward_pitch,forward_now),self._jump_peak_forward_pitch)
        jump_level=(tilt<math.radians(5))&(angular.norm(dim=-1)<.6)&(velocity.norm(dim=-1)<.15)&both&(height>.12)
        stable = (tilt<.2) & (height>.12) & (angular.norm(dim=-1)<.6) & (velocity.norm(dim=-1)<.15) & both
        grounded_recovery=(self._policy_mode==TaskMode.RECOVER)&(self._recovery_pose_id>=0)
        stable &= ~grounded_recovery | ((height-self.commands[:,2]).abs()<.01)
        if self.cfg.recovery_posture_refine:
            precise=(tilt<math.radians(self.cfg.posture_tilt_deg)) & (angular.norm(dim=-1)<self.cfg.posture_angular_limit) & (velocity.norm(dim=-1)<self.cfg.posture_speed_limit) & ((height-self.commands[:,2]).abs()<self.cfg.posture_height_tolerance)
            stable &= ~grounded_recovery | precise
        self._stable = torch.where(stable,self._stable+self.step_dt,0.)
        kin_height,kin_sides,_,_,_ = self._proprioception()
        settle_observable = (tilt<.2) & (kin_height>.12) & (angular.norm(dim=-1)<.6) & both
        self._settle_clock = torch.where(settle_observable,self._settle_clock+self.step_dt,0.)
        self._old_peak_rise.copy_(self._peak_rise)
        rise = self._chassis_height()-self._jump_start_height
        # Unloaded wheels are not enough: the chassis may still be supported.
        # Summing body contact forces cancels internal self-contact pairs.
        external_support=self.support_contacts.data.net_forces_w.sum(1).norm(dim=-1)>.15
        airborne = ~external_support & (self._elapsed > self._jump_preload_duration-.05) & (self._policy_phase>=1)
        self._air_duration = torch.where(jump & airborne,self._air_duration+self.step_dt,0.)
        self._air_seen |= jump & (self._air_duration >= .03)
        self._peak_rise = torch.where(jump,torch.maximum(self._peak_rise,rise),self._peak_rise)
        self._launch_seen |= jump & (self._policy_phase>=1) & (self._policy_phase<=2) & (self.center_of_mass_vertical_speed()>.1)
        self._old_wheel_clearance.copy_(self._peak_wheel_clearance)
        clearance=(self.wheel_bottom_z()-self._jump_ground_z[:,None]).amin(-1).clamp_min(0.)
        descending=self.center_of_mass_vertical_speed() < -.1
        preland=(clearance<=self.cfg.jump_preland_clearance)&descending&(self.cfg.jump_preland_clearance>0.)
        self._peak_wheel_clearance=torch.where((jump & self._launch_seen) | stairs, torch.maximum(self._peak_wheel_clearance, self.wheel_bottom_z().amin(-1).clamp_min(0.) if self.cfg.curriculum_stage.startswith("stairs_1step") else clearance), self._peak_wheel_clearance)
        self.last_jump_peak_clearance.copy_(self._peak_wheel_clearance)
        phase = self._policy_phase
        previous_phase=phase.clone()
        phase[jump & (phase==0) & (self._elapsed>=self._jump_preload_duration)] = 1
        push_age=self._elapsed-self._jump_phase_start
        push_min=torch.where(self._jump_height_target>=.07999,self.cfg.jump_push_min_duration,0.)
        push_complete=push_age>=push_min
        phase[jump & (phase==1) & (previous_phase==1) & push_complete & ((self._air_duration>=.02) | (push_age>=.3))] = 2
        phase[jump & (phase==2) & (previous_phase==2) & ((self._air_seen & ((any_contact & external_support)|preland)) | (self._elapsed>=1.8))] = 3
        changed=jump & (phase!=previous_phase)
        self._jump_phase_start[changed]=self._elapsed[changed]
        entered_flight=changed & (phase==2)
        self._jump_phase_start[entered_flight]-=self._air_duration[entered_flight]
        landing_stable=jump&(phase==3)&jump_level
        self._jump_level_stable=torch.where(landing_stable,self._jump_level_stable+self.step_dt,0.)
        localx = self.robot.data.root_link_pos_w[:,0]-self.scene.env_origins[:,0]
        wheel_terrain = self._terrain_height(self._wheel_axle_centers_w())
        n_steps = int(self.lesson.get("num_steps", 3))
        if self.lesson.get("stairs_direction") == "down":
            top = (wheel_terrain <= 1e-6).all(-1)
        else:
            import os as _os_top
            if _os_top.environ.get("WLR_CLIMB15_42KG", "0") == "1":
                top = (wheel_terrain >= self._env_climb_h[:, None] - 1e-4).all(-1)
            else:
                top = (wheel_terrain >= self.lesson["stair"]*n_steps-1e-6).all(-1)
        self.last_stair_x.copy_(localx)
        self.last_stair_levels.copy_(wheel_terrain/max(self.lesson['stair'],1e-6))
        course = self._course_odometry
        import os as _os_ph
        if _os_ph.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1:
            # Switch cmd_h 0.125 -> 0.1613 after reset frame so 5-frame history matches STM32 V6.6d RUNUP->JUMP 100%!
            self.commands[stairs, 2] = self.cfg.target_height
            self._height_goal[stairs] = self.cfg.target_height
            # Exact STM32 V6.6d jump phase schedule: phase 1 (thrust 0..160ms or wheel lift >=2.5cm) -> phase 2 (flight/tuck) -> phase 3 (on-top catch)!
            w_clr_ph = (self.wheel_bottom_z() - wheel_terrain).amin(-1).clamp_min(0.0)
            st_p1 = stairs & (phase == 1)
            to_p2 = st_p1 & ((self._elapsed >= 0.16) | ((self._elapsed >= 0.10) & (w_clr_ph >= 0.025)))
            phase[to_p2] = 2
            st_p2 = stairs & (phase == 2)
            to_p3 = st_p2 & ((top & both) | (self._elapsed >= 0.52))
            phase[to_p3] = 3
            self._phase_progress[:] = (self._elapsed/self.cfg.episode_length_s).clamp(0,1)
            self._update_recovery_phase(gravity)
            self._phase_progress[stairs] = torch.where(
                phase[stairs] == 1, (self._elapsed[stairs] / 0.16).clamp(0.0, 1.0),
                torch.where(phase[stairs] == 2, ((self._elapsed[stairs] - 0.12) / 0.30).clamp(0.0, 1.0),
                            ((self._elapsed[stairs] - 0.45) / 0.50).clamp(0.0, 1.0))
            )
        else:
            phase[stairs] = torch.where(course[stairs]<.25,0,torch.where(course[stairs]>.79,3,torch.where((kin_sides[stairs,0]-kin_sides[stairs,1]).abs()>.005,1,2)))
            self._phase_progress[:] = (self._elapsed/self.cfg.episode_length_s).clamp(0,1)
            self._update_recovery_phase(gravity)
            self._phase_progress[stairs] = torch.where(phase[stairs]==0,course[stairs]/.25,torch.where(phase[stairs]==3,(course[stairs]-.79)/.21,(course[stairs]-.35)/.66)).clamp(0,1)
        age=self._elapsed-self._jump_phase_start
        flight_time=(2*torch.sqrt(2*self._jump_height_target.clamp_min(.005)/9.81)).clamp(.12,.5)
        self._phase_progress[jump] = torch.where(phase[jump]==0,self._elapsed[jump]/self._jump_preload_duration[jump],torch.where(phase[jump]==1,age[jump]/.3,torch.where(phase[jump]==2,age[jump]/flight_time[jump],age[jump]/.4))).clamp(0,1)
        # A 15cm target cannot pass at 12cm: enforce the lower bound literally.
        jump_accuracy=(self._peak_wheel_clearance>=self._jump_height_target) & (self._peak_wheel_clearance<=self._jump_height_target+.02)
        on_surface=((self.wheel_bottom_z()-wheel_terrain).abs()<.008).all(-1) & ((self.wheel_bottom_z()-wheel_terrain)>=-.003).all(-1)
        recovery_hold=self.cfg.posture_hold_s if self.cfg.recovery_posture_refine else .4
        if "obs_fwd_lanes" in self.lesson:
            self.task_success[:] = stairs & (localx > 1.75) & (tilt < 0.20) & both
        elif "ramp_lanes" in self.lesson:
            ramp_air = stairs & (~any_contact) & (localx >= self._env_ramp_lip_x - 0.15) & (self.wheel_bottom_z().amin(-1) > 0.05)
            self._env_ramp_air_seen |= ramp_air
            ramp_landed = stairs & self._env_ramp_air_seen & both & (localx > self._env_ramp_lip_x + 0.25) & (wheel_terrain <= 1e-6).all(-1) & (tilt < 0.25) & (height > 0.12)
            self._env_ramp_land_hold = torch.where(ramp_landed, self._env_ramp_land_hold + self.step_dt, 0.0)
            self.task_success[:] = ramp_landed & (self._env_ramp_land_hold >= 0.40)
        else:
            if "multi_down_lanes" in self.lesson:
                step_w = float(self.lesson.get("step_width", 0.15))
                stair_goal_x = 0.35 + (self._env_down_nsteps - 1.0) * step_w + 0.55
            elif self.lesson.get("stairs_climb_v2", False):
                step_w = float(self.lesson.get("step_width", 0.26))
                stair_goal_x = 0.35 + (n_steps - 1) * step_w + 0.35
            else:
                import os as _os_gx
                _sj_gx = _os_gx.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1
                stair_goal_x = 0.50 if _sj_gx else (0.65 if int(self.lesson.get("num_steps", 3)) == 1 else 1.0)
            self.task_success[:] = (recovery & (self._stable>=recovery_hold)) | (jump & (phase==3) & self._air_seen & self._launch_seen & jump_accuracy & (self._stable>=.2)) | (stairs & top & on_surface & (localx>stair_goal_x) & (tilt<.25) & both & ((self._elapsed >= 0.65) if _sj_gx else True))
        high_jump=jump&(self._jump_height_target>=.07999)
        self.task_success &= ~jump|((self._jump_peak_backward_pitch<=math.radians(20))&(self._jump_peak_forward_pitch<=math.radians(40))&(self._jump_level_stable>=max(self.cfg.jump_landing_hold_s,.5)))
        endpoint=self.closure_gaps_mm()
        self.current_frame_closure_mm.copy_(endpoint.amax(-1))
        torch.maximum(self._policy_closure_peak,endpoint,out=self._policy_closure_peak)
        gap = self._policy_closure_peak.amax(-1)
        self.max_closure_mm = torch.maximum(self.max_closure_mm,gap)
        invalid = (gap>self.cfg.max_closure_gap_mm) | ~torch.isfinite(self.robot.data.root_state_w).all(-1) | ~torch.isfinite(self.robot.data.joint_pos).all(-1)
        drift = (self.robot.data.root_link_pos_w[:,:2]-self.origin_xy).norm(dim=-1)
        if "obs_fwd_lanes" in self.lesson:
            near_obs_t = (self._env_obs_lane_id != 0) & (
                ((localx >= 0.25) & (localx <= 0.72)) | ((localx >= 0.95) & (localx <= 1.42))
            )
            down_tilt_lim = torch.where(
                near_obs_t,
                torch.full_like(tilt, math.radians(42.0)),
                torch.full_like(tilt, math.radians(24.0)),
            )
        else:
            import os as _os_tl
            _climb15 = _os_tl.environ.get("WLR_CLIMB15_42KG", "0") == "1"
            _sjump42 = _os_tl.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1" and int(self.lesson.get("num_steps", 3)) == 1
            down_tilt_lim = 1.35 if _climb15 else (1.18 if _sjump42 else (1.25 if ("multi_down_lanes" in self.lesson or "ramp_lanes" in self.lesson or self.lesson.get("stairs_climb_v2", False)) else 0.9))
        fallen = (~recovery & (tilt>torch.where(ordinary,.75,down_tilt_lim))) | (drift>self.cfg.max_episode_displacement)
        if "obs_fwd_lanes" in self.lesson:
            localy = self.robot.data.root_link_pos_w[:, 1] - self.scene.env_origins[:, 1]
            fallen |= stairs & ((localy - self._env_obs_lane_y).abs() > 0.45)
            fallen |= stairs & (localx < -0.35)
            fallen |= stairs & (self._elapsed > 2.8) & (localx < 0.35)
            fallen |= stairs & (self._elapsed > 5.5) & (localx < 1.00)
            fallen |= stairs & (height < 0.085)
        if self.lesson.get("stairs_climb_v2", False):
            localy = self.robot.data.root_link_pos_w[:, 1] - self.scene.env_origins[:, 1]
            fallen |= stairs & ((localy - 3.0).abs() > 0.48)
            fallen |= stairs & (localx < -0.40)
            fallen |= stairs & (self._elapsed > 3.5) & (localx < 0.35)
            fallen |= stairs & (height < 0.080)
        if "multi_down_lanes" in self.lesson:
            # Ban standing still, reversing, lane-dodging, and belly-sliding on stairs!
            localy = self.robot.data.root_link_pos_w[:, 1] - self.scene.env_origins[:, 1]
            fallen |= stairs & ((localy - self._env_down_lane_y).abs() > 0.45)
            fallen |= stairs & (localx < -0.35)
            fallen |= stairs & (self._elapsed > 2.5) & (localx < 0.35)
            min_h_down = 0.115 if self.lesson.get("strict_down", False) else 0.085
            fallen |= stairs & (height < min_h_down)
            if self.lesson.get("strict_down", False):
                fallen |= stairs & (tilt > 0.65)
                fallen |= stairs & (pitch_now > math.radians(22.0))
        if _climb15:
            localy = self.robot.data.root_link_pos_w[:, 1] - self.scene.env_origins[:, 1]
            fallen |= stairs & ((localy - self._env_climb_y).abs() > 0.45)
            fallen |= stairs & (localx < -0.55)
            fallen |= stairs & (self._elapsed > 2.8) & (localx < 0.35)
        if _sjump42:
            localy = self.robot.data.root_link_pos_w[:, 1] - self.scene.env_origins[:, 1]
            fallen |= stairs & ((localy - 3.0).abs() > 0.48)
            fallen |= stairs & (localx < -0.45)
            fallen |= stairs & (self._elapsed > 1.8) & (localx < 0.35)
            # Only check low chassis height AFTER takeoff/step-crossing (t > 0.55 s), never mid-jump!
            fallen |= stairs & (self._elapsed > 0.55) & (height < 0.075)
        if "ramp_lanes" in self.lesson:
            # Strict ramp rules: no dodging (|y-lane_y|>0.50m), NO reversing (x<-0.70m), no stalling, NO nose-dive (>55 deg), NO belly-slide (height<0.095m)!
            localy = self.robot.data.root_link_pos_w[:, 1] - self.scene.env_origins[:, 1]
            fallen |= stairs & ((localy - self._env_ramp_lane_y).abs() > 0.50)
            fallen |= stairs & (localx < -0.70)
            fallen |= stairs & (self._elapsed > 2.5) & (localx < 0.60)
            fallen |= stairs & (pitch_now > math.radians(55.0))
            fallen |= stairs & (height < 0.095)
        fallen |= ordinary & (self._termination_height()<.085)
        # Hip origins can sit below the floor while the body is safely supported.
        # Detect severe tunnelling from enabled collision geometry instead.
        floor_z=self.scene.env_origins[:,2]
        fallen |= self._minimum_collision_height()<floor_z-.05
        settled_miss=jump & (phase==3) & (self._stable>=.2) & ~jump_accuracy
        missed_jump = jump & ((self._elapsed>=3.5) | settled_miss) & ~self.task_success
        pitch_limit = jump & ((self._jump_peak_backward_pitch > math.radians(20)) | (self._jump_peak_forward_pitch > math.radians(40)))
        terminal = invalid | fallen | missed_jump | pitch_limit | self.task_success
        timeout = self._elapsed >= torch.where(stairs, self.cfg.episode_length_s if _sjump42 else 20., 8.) - self.step_dt * .5
        ordinary_success = ordinary & timeout & ~terminal & stable & ((velocity[:,0]-self.commands[:,0]).abs()<.025) & ((angular[:,2]-self.commands[:,1]).abs()<.03)
        self.task_success |= ordinary_success
        self.task_success &= ~invalid & ~fallen
        self.last_jump_air_seen.copy_(self._air_seen)
        self.last_jump_peak_pitch.copy_(self._jump_peak_pitch)
        self.last_jump_peak_backward_pitch.copy_(self._jump_peak_backward_pitch)
        self.last_jump_peak_forward_pitch.copy_(self._jump_peak_forward_pitch)
        self.last_jump_level_stable.copy_(self._jump_level_stable)
        self.last_jump_launch_seen.copy_(self._launch_seen)
        self.last_task_stable_s.copy_(self._stable)
        self.last_task_speed.copy_(velocity.norm(dim=-1))
        self.last_task_tilt.copy_(tilt)
        self.last_task_height.copy_(height)
        self.last_step_closure_mm.copy_(gap)
        self.last_invalid.copy_(invalid)
        self.last_invalid_motor_velocity.copy_(torch.where(invalid[:,None],self.robot.data.joint_vel[:,self._diagnostic_motor_ids],0.))
        self.last_invalid_motor_torque.copy_(torch.where(invalid[:,None],self.robot.data.applied_torque[:,self._diagnostic_motor_ids],0.))
        self.last_invalid_passive_velocity.copy_(torch.where(invalid[:,None],self.robot.data.joint_vel[:,self._diagnostic_passive_ids],0.))
        self.last_invalid_closure_gaps.copy_(torch.where(invalid[:,None],self._policy_closure_peak,0.))
        self.last_fallen.copy_(fallen | missed_jump | pitch_limit)
        return terminal,timeout

    def _get_rewards(self):
        normal_reward = super()._get_rewards()
        self.extras["log"].update({
            "Closure/current_endpoint_max_mm":self.current_frame_closure_mm.max(),
            "Closure/physics_interval_max_mm":self.last_step_closure_mm.max(),
            "Closure/episode_accumulated_max_mm":self.max_closure_mm.max(),
            "Closure/invalid_fraction":self.last_invalid.float().mean(),
        })
        gravity,velocity,angular = self._control_state()
        upright = -gravity[:,2]
        height = self._chassis_height()
        both,_ = self._contact()
        mode,phase = self._policy_mode,self._policy_phase
        energy = .015*self.actions.square().sum(-1)
        smooth = .03*(self.actions-self.last_actions).square().sum(-1)
        regularizer = energy+smooth+.02*angular.square().sum(-1)
        recover = (-2*(1-upright) - ((height-self.cfg.target_height).abs()/.08).clamp_max(2.)-regularizer)*self.step_dt
        recover += 3*(upright-self._previous_upright)
        if self.cfg.recovery_posture_refine:
            pitch=torch.atan2(gravity[:,0],-gravity[:,2])
            roll=torch.atan2(-gravity[:,1],-gravity[:,2])
            level=torch.exp(-((pitch/math.radians(self.cfg.posture_reward_width_deg)).square()+(roll/math.radians(self.cfg.posture_reward_width_deg)).square()))
            # Preserve freedom during the stand-up motion. Precision is rewarded
            # once the body is near upright and both tires provide support.
            gate=torch.sigmoid((upright-.94)/.02)*both.float()
            precision=6*level+self.cfg.posture_height_reward_weight*torch.exp(-((height-self.commands[:,2])/self.cfg.posture_height_tolerance).square())
            precision-=(gravity[:,:2]/math.sin(math.radians(8.))).square().sum(-1)
            precision-=.5*(angular[:,:2]/.25).square().sum(-1)+.2*(velocity[:,:2]/.05).square().sum(-1)
            recover+=gate*precision*self.step_dt
        self._previous_upright.copy_(upright)
        support,_s,_x,_v,_valid = self._proprioception()
        crouch = torch.exp(-((support-self.cfg.jump_preload_height)/.015).square())
        o_offset = quat_apply(self.robot.data.root_link_quat_w,self._hip_origins.mean(0).expand(self.num_envs,-1))
        vertical_speed = self.robot.data.root_link_lin_vel_w[:,2]+torch.cross(self.robot.data.root_link_ang_vel_w,o_offset,dim=-1)[:,2]
        tilt=torch.acos(upright.clamp(-1.,1.))
        rocking=angular[:,:2].square().sum(-1)
        pitch=torch.atan2(gravity[:,0],-gravity[:,2])
        backward_pitch,backward_rate=backward_pitch_terms(pitch,angular[:,1])
        high_jump=mode==TaskMode.JUMP
        jump_upright=torch.where(high_jump,(gravity[:,0].square()+gravity[:,2].square()).sqrt().clamp(0,1),upright)
        roll=torch.atan2(-gravity[:,1],-gravity[:,2])
        jump_tilt_sq=torch.where(high_jump,roll.square()+backward_pitch.square(),tilt.square())
        rocking=torch.where(high_jump,angular[:,0].square()+backward_rate.square(),rocking)
        jump_regularizer=torch.where(high_jump,energy+smooth+.02*(angular[:,0].square()+angular[:,2].square()+backward_rate.square()),regularizer)
        flight_reward = torch.where(self._air_seen,2*jump_upright-.2*rocking, -1.)
        jump_target=self._jump_height_target.clamp_min(.005)
        goal_met=(self._peak_wheel_clearance>=jump_target) & (self._peak_wheel_clearance<=jump_target+.02)
        landing_reward = torch.where(self._air_seen & goal_met,
            5*jump_upright+3*both.float()-4*jump_tilt_sq-1.5*rocking-3*velocity[:,:2].square().sum(-1),-1.)
        push_reward = (6*self.center_of_mass_vertical_speed().clamp(-1,2.5) + 1.5*jump_upright - 2.0*both.float()
                       - 4*jump_tilt_sq - .75*rocking)
        jump = (torch.where(phase==0,2*crouch,torch.where(phase==1,push_reward,torch.where(phase==2,flight_reward,landing_reward))) - jump_regularizer - .5*velocity[:,:2].square().sum(-1) - 2*((self._peak_wheel_clearance-jump_target)/jump_target).clamp_min(0.))*self.step_dt
        jump += 8*(torch.minimum(self._peak_wheel_clearance,jump_target)-torch.minimum(self._old_wheel_clearance,jump_target))/jump_target
        pitch=torch.atan2(gravity[:,0],-gravity[:,2])
        pitch_weight=torch.where(phase==0,2.,torch.where(phase==1,1.,torch.where(phase==2,3.,4.)))
        rate_weight=torch.where(phase==1,.05,torch.where(phase==2,.15,.3))
        attitude_cost=pitch_weight*(backward_pitch/.15).square().clamp_max(25)+rate_weight*backward_rate.square().clamp_max(49)
        # Penalize impending backward rotation before the angle crosses zero.
        # Forward recovery has a positive pitch rate and reduces this prediction.
        predicted_backward=(-pitch-.08*angular[:,1]).clamp_min(0.)
        anticipation_weight=torch.where(phase==1,4.,torch.where(phase==2,2.,0.))
        attitude_cost+=anticipation_weight*(predicted_backward/.15).square().clamp_max(25)
        jump-=torch.where(mode==TaskMode.JUMP,attitude_cost,0.)*self.step_dt
        if self.cfg.jump_coordinated_actuation:
            selected=(mode==TaskMode.JUMP)&(self._jump_height_target>=.07999)
            preparing=selected&((phase==3)|((phase==2)&(self._phase_progress>.4)))
            mass=self.robot.data.default_mass.to(self.device)
            com=(self.robot.data.body_com_pos_w*mass[:,:,None]).sum(1)/mass.sum(1)[:,None]
            forward=torch.stack((self.initial_heading.cos(),self.initial_heading.sin(),torch.zeros_like(pitch)),-1)
            capture=(.04*velocity[:,0]).clamp(-.03,.03)
            placement=((self._wheel_axle_centers_w().mean(1)-com)*forward).sum(-1)-capture
            support_goal=.14+.0213*((.15-pitch.abs())/.15).clamp(0,1)
            geometry_cost=2*(placement/.03).square().clamp_max(16)+((support-support_goal)/.02).square().clamp_max(16)
            jump-=torch.where(preparing,geometry_cost,0.)*self.step_dt
            margin=((self.last_step_closure_mm-.90).clamp_min(0.)/max(self.cfg.max_closure_gap_mm-.90,.05)).square().clamp_max(9)
            jump-=torch.where(selected,5*margin,0.)*self.step_dt
            self.extras['log']['Jump/landing_placement_error_mm']=torch.where(preparing,placement.abs()*1000,0.).max()
        self.extras['log']['Jump/peak_pitch_deg']=self._jump_peak_pitch.max().rad2deg()
        self.extras['log']['Jump/peak_backward_pitch_deg']=self._jump_peak_backward_pitch.max().rad2deg()
        self.extras['log']['Jump/peak_forward_pitch_deg']=self._jump_peak_forward_pitch.max().rad2deg()
        # A vertical jump has zero differential-height and fore/aft commands.
        alignment=((_s[:,0]-_s[:,1])/.04).square()+(_x/.04).square()
        jump -= .5*alignment.clamp_max(8.)*self.step_dt
        x = self.robot.data.root_link_pos_w[:,0]
        z_now = self.robot.data.root_link_pos_w[:,2]
        dx = (x-self._previous_x).clamp(-.02,.02)
        dz_down = (self._previous_z - z_now).clamp(0.0, 0.03)
        dz_up = (z_now - self._previous_z).clamp(0.0, 0.03)
        self._previous_x.copy_(x)
        self._previous_z.copy_(z_now)
        heading = torch.atan2(torch.sin(self._heading_reference()-self._heading(self.robot.data.root_link_quat_w)),torch.cos(self._heading_reference()-self._heading(self.robot.data.root_link_quat_w)))
        if "obs_fwd_lanes" in self.lesson:
            # Calm-flat + reactive RC-FWD (-vx) obstacle climbing reward (ZERO flat-ground hip twitching!)
            h_obs = max(float(self.lesson["stair"]), 0.02)
            wt_o = self._terrain_height(self._wheel_axle_centers_w())
            localx_o = self.robot.data.root_link_pos_w[:, 0] - self.scene.env_origins[:, 0]
            is_flat_lane = (self._env_obs_lane_id == 0).float()
            near_e1 = ((localx_o >= 0.22) & (localx_o <= 0.65)).float()
            near_e2 = ((localx_o >= 0.92) & (localx_o <= 1.35)).float()
            near_obs = (1.0 - is_flat_lane) * torch.maximum(near_e1, near_e2)
            flat_mask = 1.0 - near_obs
            wheel_clr_o = (self.wheel_bottom_z() - wt_o).amin(-1).clamp(0.0, h_obs + 0.06)
            v_world_o = -velocity[:, 0]
            target_v_o = (-self.commands[:, 0]).clamp(0.32, 0.60)
            vx_track_o = 6.0 * torch.exp(-((v_world_o - target_v_o) / 0.18).square())
            q_hips_o = self.robot.data.joint_pos[:, self.hip_ids]
            qd_hips_o = self.robot.data.joint_vel[:, self.hip_ids]
            lr_sym_o = (q_hips_o[:, 0] - q_hips_o[:, 2]).square() + (q_hips_o[:, 1] - q_hips_o[:, 3]).square()
            hip_da_o = (self.actions[:, [0, 1, 3, 4]] - self.last_actions[:, [0, 1, 3, 4]]).square().sum(dim=-1)
            wheel_da_o = (self.actions[:, [2, 5]] - self.last_actions[:, [2, 5]]).square().sum(dim=-1)
            hip_vel_o = qd_hips_o.square().sum(dim=-1)
            h_track_o = (2.0 * flat_mask + 0.4 * near_obs) * torch.exp(-((height - 0.1613) / 0.025).square())
            poise_o = (2.0 * flat_mask + 0.8 * near_obs) * torch.exp(-(pitch / 0.18).square())
            post_obs_o = (1.0 - is_flat_lane) * (((localx_o > 0.65) & (localx_o < 0.92)) | (localx_o > 1.35)).float()
            post_stab_o = post_obs_o * (3.5 * torch.exp(-(pitch / 0.14).square()) * (v_world_o > 0.15).float())
            hop_bonus_o = near_obs * (10.0 * (wheel_clr_o / h_obs).clamp(0.0, 1.25))
            # ZERO free survival reward for creeping below 0.12 m/s! Must drive smoothly over obstacle and stabilize!
            move_gate_o = (((v_world_o - 0.12) / 0.20).clamp(0.0, 1.0) + (wheel_clr_o > 0.010).float()).clamp(0.0, 1.0)
            upright_o = (tilt < math.radians(24.0)).float()
            step_obs_rew = (
                move_gate_o * (1.2 + 1.5 * upright + h_track_o + poise_o)
                + vx_track_o * ((v_world_o > 0.12).float())
                + post_stab_o
                + hop_bonus_o
                - (8.0 * flat_mask + 3.0 * near_obs) * pitch.square()
                - (1.60 * flat_mask + 0.15 * near_obs) * hip_da_o
                - (0.15 * flat_mask + 0.015 * near_obs) * hip_vel_o
                - 0.06 * wheel_da_o
                - 24.0 * lr_sym_o
                - 18.0 * roll.square()
                - 4.5 * heading.square()
                - 2.0 * velocity[:, 1].square()
                - (0.60 * flat_mask + 0.25 * near_obs) * angular[:, 1].square()
                - 0.50 * angular[:, 0].square()
            ).clamp_min(0.0)
            done_bonus_o = 18.0 * (localx_o > 1.75).float() * (tilt < 0.20).float()
            stairs = step_obs_rew * self.step_dt + 45.0 * dx.clamp(-0.005, 0.020) * upright_o + done_bonus_o
        elif "ramp_lanes" in self.lesson:
            both_r, any_contact_r = self._contact()
            localx_r = self.robot.data.root_link_pos_w[:, 0] - self.scene.env_origins[:, 0]
            in_air_r = (~any_contact_r & (localx_r >= self._env_ramp_lip_x - 0.15)).float()
            after_lip_r = (self._env_ramp_air_seen & both_r & (localx_r > self._env_ramp_lip_x + 0.25)).float()
            q_hips_r = self.robot.data.joint_pos[:, self.hip_ids]
            lr_sym_r = (q_hips_r[:, 0] - q_hips_r[:, 2]).square() + (q_hips_r[:, 1] - q_hips_r[:, 3]).square()
            hip_da_r = (self.actions[:, [0, 1, 3, 4]] - self.last_actions[:, [0, 1, 3, 4]]).square().sum(dim=-1)
            wheel_da_r = (self.actions[:, [2, 5]] - self.last_actions[:, [2, 5]]).square().sum(dim=-1)
            target_vx_r = torch.where(after_lip_r > 0.5, torch.zeros_like(self.commands[:, 0]), self.commands[:, 0])
            vx_track_r = 5.0 * torch.exp(-((velocity[:, 0] - target_vx_r) / 0.40).square())
            # Strong mid-air nose-up poise (-6 deg) + pitch-rate arrest teaches reaction-wheel air attitude control!
            level_air_r = in_air_r * (8.0 * torch.exp(-((pitch + 0.10) / 0.22).square()) + 4.0 * torch.exp(-(angular[:, 1] / 1.5).square()))
            clr_r = self.wheel_bottom_z().amin(-1).clamp(0.0, 0.60)
            land_stab_r = after_lip_r * (8.0 * upright + 4.0 * torch.exp(-((height - 0.160) / 0.050).square()) + 3.0 * torch.exp(-(pitch / 0.20).square()))
            move_gate_r = torch.maximum(after_lip_r, (velocity[:, 0] / 0.35).clamp(0.0, 1.0))
            step_ramp_rew = (
                move_gate_r * (1.5 + 2.0 * upright)
                + vx_track_r
                + 12.0 * clr_r * (tilt < 0.70).float()
                + level_air_r
                + land_stab_r
                - 12.0 * roll.square()
                - 3.5 * heading.square()
                - 2.0 * velocity[:, 1].square()
                - 8.0 * lr_sym_r
                - 0.30 * angular[:, 1].square()
                - 0.50 * angular[:, 0].square()
                - 0.20 * hip_da_r
                - 0.05 * wheel_da_r
            ).clamp_min(0.0)
            stairs = step_ramp_rew * self.step_dt + 16.0 * dx * (pitch < 0.50).float()
        elif "multi_down_lanes" in self.lesson:
            both_d, _ = self._contact()
            wt_d = self._terrain_height(self._wheel_axle_centers_w())
            on_floor_d = (wt_d <= 1e-6).all(-1).float()
            on_step_d = (both_d & (wt_d > 1e-6).any(-1)).float()
            q_hips_d = self.robot.data.joint_pos[:, self.hip_ids]
            lr_sym_d = (q_hips_d[:, 0] - q_hips_d[:, 2]).square() + (q_hips_d[:, 1] - q_hips_d[:, 3]).square()
            hip_da_d = (self.actions[:, [0, 1, 3, 4]] - self.last_actions[:, [0, 1, 3, 4]]).square().sum(dim=-1)
            wheel_da_d = (self.actions[:, [2, 5]] - self.last_actions[:, [2, 5]]).square().sum(dim=-1)
            # Controlled descent speed: reverse mode descends at body vx = -0.35 m/s (+X world), forward at +0.28 m/s
            is_rev = bool(self.lesson.get("stairs_reverse", False))
            v_world_down = -velocity[:, 0] if is_rev else velocity[:, 0]
            target_v_down = torch.where(on_floor_d > 0.5, torch.full_like(v_world_down, 0.25),
                                        torch.full_like(v_world_down, 0.35 if is_rev else 0.28))
            vx_track_d = 4.5 * torch.exp(-((v_world_down - target_v_down) / 0.18).square())
            brake_step_d = 3.5 * on_step_d * torch.exp(-((v_world_down - 0.30) / 0.18).square())
            move_gate = torch.maximum(on_floor_d, (v_world_down / 0.15).clamp(0.0, 1.0))
            if is_rev:
                # Reverse descent: heavy +21mm battery uphill -> level/slight-uphill pitch (0 to +6 deg), tall legs (0.205m)!
                poise_d = 4.5 * torch.exp(-((pitch - 0.05) / 0.25).square())
                fwd_pitch_pen = 10.0 * (-pitch).clamp_min(0.0).square()
                h_comp_d = 2.0 * torch.exp(-((height - 0.205) / 0.055).square())
                runaway_vx_pen = 10.0 * (v_world_down - 0.70).clamp_min(0.0).square()
                dx_capped = dx.clamp(-0.002, 0.0055)
            else:
                poise_d = 5.5 * torch.exp(-((pitch + 0.20) / 0.22).square())
                fwd_pitch_pen = (45.0 if self.lesson.get("strict_down", False) else 14.0) * pitch.clamp_min(0.0).square()
                h_comp_d = 1.5 * torch.exp(-((height - 0.160) / 0.055).square())
                runaway_vx_pen = 12.0 * (v_world_down - 0.45).clamp_min(0.0).square()
                dx_capped = dx.clamp(-0.002, 0.0035)
            upright_gate = (tilt < 0.75).float()
            if self.lesson.get("down_land_bonus", False):
                localx_b = self.robot.data.root_link_pos_w[:, 0] - self.scene.env_origins[:, 0]
                past_edge = (localx_b > 0.50).float()
                landed_b = on_floor_d * past_edge * (tilt < 0.30).float()
                cleared_b = past_edge * (wt_d < 1e-6).any(-1).float()
                down_bonus = 14.0 * landed_b + 4.0 * cleared_b * upright + 10.0 * torch.relu(localx_b - 0.30).clamp_max(0.5)
            else:
                down_bonus = 0.0
            step_down_rew = (
                move_gate * (1.5 + 2.0 * upright + poise_d + h_comp_d)
                + down_bonus
                + vx_track_d
                + brake_step_d
                + 6.0 * on_floor_d * upright
                - fwd_pitch_pen
                - runaway_vx_pen
                - 15.0 * roll.square()
                - 4.0 * heading.square()
                - 2.5 * velocity[:, 1].square()
                - 15.0 * lr_sym_d
                - 0.30 * angular[:, 1].square()
                - 0.50 * angular[:, 0].square()
                - 0.18 * hip_da_d
                - 0.05 * wheel_da_d
            ).clamp_min(0.0)
            stairs = step_down_rew * self.step_dt + 20.0 * dx_capped * upright_gate
        elif self.lesson.get("stairs_climb_v2", False):
            n_st = max(int(self.lesson.get("num_steps", 3)), 1)
            step_h_u = max(float(self.lesson["stair"]), 0.02)
            step_w_u = float(self.lesson.get("step_width", 0.26))
            wt_u = self._terrain_height(self._wheel_axle_centers_w())
            level_frac = (wt_u / (step_h_u * n_st)).clamp(0.0, 1.0).mean(-1)
            on_top_u = (wt_u >= step_h_u * n_st - 1e-6).all(-1).float()
            localx_u = self.robot.data.root_link_pos_w[:, 0] - self.scene.env_origins[:, 0]
            # Wheel clearance above current terrain (rewards hopping over risers > 4cm wheel radius!)
            wheel_clr_u = (self.wheel_bottom_z() - wt_u).amin(-1).clamp(0.0, step_h_u + 0.05)
            near_riser_u = torch.zeros_like(localx_u)
            for si in range(n_st):
                rx = 0.35 + step_w_u * si
                near_riser_u = torch.maximum(near_riser_u, ((localx_u >= rx - 0.28) & (localx_u <= rx + 0.05)).float())
            vz_up_u = self.center_of_mass_vertical_speed().clamp(0.0, 2.2)
            q_hips_u = self.robot.data.joint_pos[:, self.hip_ids]
            lr_sym_u = (q_hips_u[:, 0] - q_hips_u[:, 2]).square() + (q_hips_u[:, 1] - q_hips_u[:, 3]).square()
            hip_da_u = (self.actions[:, [0, 1, 3, 4]] - self.last_actions[:, [0, 1, 3, 4]]).square().sum(dim=-1)
            wheel_da_u = (self.actions[:, [2, 5]] - self.last_actions[:, [2, 5]]).square().sum(dim=-1)
            vx_track_u = 3.0 * torch.exp(-((velocity[:, 0] - self.commands[:, 0]) / 0.28).square())
            h_comp_u = 1.0 * torch.exp(-((height - 0.160) / 0.075).square())
            # Require either moving forward OR hopping upward near a riser (zero reward for pushing statically into a wall!)
            hop_bonus_u = near_riser_u * (18.0 * (wheel_clr_u / step_h_u).clamp(0.0, 1.3) + 5.0 * vz_up_u)
            move_gate_u = torch.maximum(on_top_u, ((velocity[:, 0] / 0.15).clamp(0.0, 1.0) + (wheel_clr_u > 0.015).float()).clamp(0.0, 1.0))
            upright_u = (tilt < 0.75).float()
            step_up_rew = (
                move_gate_u * (1.0 + 1.8 * upright + h_comp_u)
                + vx_track_u
                + hop_bonus_u * upright_u
                + 16.0 * level_frac * upright
                + 8.0 * on_top_u * upright
                - 12.0 * roll.square()
                - 4.0 * heading.square()
                - 2.0 * velocity[:, 1].square()
                - 8.0 * lr_sym_u
                - 0.20 * angular[:, 1].square()
                - 0.40 * angular[:, 0].square()
                - 0.10 * hip_da_u
                - 0.04 * wheel_da_u
            ).clamp_min(0.0)
            stairs = step_up_rew * self.step_dt + (24.0 * dx + 25.0 * dz_up) * upright_u
        elif int(self.lesson.get("num_steps", 3)) == 1:
            import os as _os_r
            step_h = max(float(self.lesson["stair"]), 0.02)
            localx_s = self.robot.data.root_link_pos_w[:, 0] - self.scene.env_origins[:, 0]
            wt_s = self._terrain_height(self._wheel_axle_centers_w())
            on_top_s = (wt_s >= step_h - 1e-6).float().mean(-1)
            both_top_s = (wt_s >= step_h - 1e-6).all(-1).float()
            near_edge = ((localx_s >= 0.05) & (localx_s <= 0.45)).float()
            vz_up = self.center_of_mass_vertical_speed().clamp(-0.5, 2.5)
            wheel_lift = (self.wheel_bottom_z().mean(-1) / step_h).clamp(0.0, 1.3)
            if _os_r.environ.get("WLR_CLIMB15_42KG", "0") == "1":
                step_h_env = self._env_climb_h.clamp_min(0.04)
                on_top_s = (wt_s >= step_h_env[:, None] - 1e-4).float().mean(-1)
                both_top_s = (wt_s >= step_h_env[:, None] - 1e-4).all(-1).float()
                wheel_lift_env = (self.wheel_bottom_z().mean(-1) / step_h_env).clamp(0.0, 1.3)
                q_hips_s = self.robot.data.joint_pos[:, self.hip_ids]
                lr_sym_s = (q_hips_s[:, 0] - q_hips_s[:, 2]).square() + (q_hips_s[:, 1] - q_hips_s[:, 3]).square()
                hip_da_s = (self.actions[:, [0, 1, 3, 4]] - self.last_actions[:, [0, 1, 3, 4]]).square().sum(dim=-1)
                wheel_da_s = (self.actions[:, [2, 5]] - self.last_actions[:, [2, 5]]).square().sum(dim=-1)
                # Pure belly-crawl reward: NO jumping, NO wheelie, reward climbing & standing cleanly on top!
                before_edge = (localx_s < 0.33).float()
                jump_pen = 4.0 * before_edge * (vz_up - 0.35).clamp_min(0.0)
                wheelie_pen = 5.0 * (1.0 - both_top_s) * (-pitch - 0.28).clamp_min(0.0)
                move_gate_s = torch.maximum(on_top_s, ((velocity[:, 0] / 0.20).clamp(0.0, 1.0) + (wheel_lift_env > 0.20).float()).clamp(0.0, 1.0))
                h_tgt_s = torch.where(both_top_s > 0.5, torch.full_like(height, 0.1613), torch.full_like(height, 0.242))
                h_rew_s = 2.0 * torch.exp(-((height - h_tgt_s) / 0.045).square())
                past_edge = ((localx_s - 0.35) / 0.35).clamp(0.0, 1.0)
                stairs = (
                    (move_gate_s * (1.2 * upright + h_rew_s)
                     + 8.0 * past_edge * (tilt < 0.85).float()
                     + 18.0 * on_top_s * (tilt < 0.85).float()
                     + 24.0 * both_top_s * upright
                     + 6.0 * near_edge * wheel_lift_env
                     - jump_pen
                     - wheelie_pen
                     - 10.0 * roll.square()
                     - 4.0 * heading.square()
                     - 2.0 * velocity[:, 1].square()
                     - 8.0 * lr_sym_s
                     - 0.10 * hip_da_s
                     - 0.03 * wheel_da_s).clamp_min(0.0)
                ) * self.step_dt + 30.0 * dx.clamp(-0.01, 0.03) * (tilt < 0.95).float()
            elif _os_r.environ.get("WLR_STAIR_JUMP_42KG", "0") == "1":
                # Real 4.20 kg + wide CoM DR forward step-jump reward (v5: 200rpm hip + 320rpm wheel + dense peak-lift & air-forward rewards!):
                q_hips_s = self.robot.data.joint_pos[:, self.hip_ids]
                lr_sym_s = (q_hips_s[:, 0] - q_hips_s[:, 2]).square() + (q_hips_s[:, 1] - q_hips_s[:, 3]).square()
                hip_da_s = (self.actions[:, [0, 1, 3, 4]] - self.last_actions[:, [0, 1, 3, 4]]).square().sum(dim=-1)
                wheel_da_s = (self.actions[:, [2, 5]] - self.last_actions[:, [2, 5]]).square().sum(dim=-1)
                wheel_yaw_diff = (self.actions[:, 2] + self.actions[:, 5]).square()
                wheel_abs_z = self.wheel_bottom_z().amin(-1).clamp_min(0.0)
                straight_gate = torch.exp(-(heading / 0.30).square())
                pre_top = (1.0 - both_top_s)
                air_mask = (wheel_abs_z > 0.020).float()
                # One-time dense peak wheel-height progress bonus (strong gradient from 14 cm -> 21 cm!)
                cap_h = step_h + 0.06
                d_peak_h = (self._peak_wheel_clearance.clamp_max(cap_h) - self._old_wheel_clearance.clamp_max(cap_h)).clamp_min(0.0)
                # Dense forward progress: massive bonus when airborne so robot lands DEEP inside step (x >= 0.44m, never grazing 0.35m corner!)
                fwd_dx = dx.clamp(-0.005, 0.05) * (tilt < 1.00).float() * straight_gate
                stall_pen = pre_top * ((self._elapsed > 0.45) & (velocity[:, 0] < 0.12) & (wheel_abs_z < 0.025)).float() * 3.0
                # Smooth 22-deg landing funnel + HUGE extra bonus for landing DEEP inside top (x>=0.43m) & standing flat (<14 deg)!
                land_ok = torch.exp(-(pitch / math.radians(22.0)).square()) * torch.exp(-(roll / math.radians(14.0)).square())
                level_top = torch.exp(-(pitch / math.radians(14.0)).square()) * torch.exp(-(roll / math.radians(10.0)).square())
                deep_top = both_top_s * ((localx_s - 0.36) / 0.10).clamp(0.0, 1.0)
                top_nose_rest_pen = both_top_s * (self._elapsed > 0.65).float() * (pitch.abs() - math.radians(22.0)).clamp_min(0.0).square() * 10.0
                top_h_rew = both_top_s * land_ok * 16.0 * torch.exp(-((height - 0.160) / 0.045).square())
                past_top = ((localx_s - 0.35) / 0.25).clamp(0.0, 1.0) * both_top_s
                nose_dive_pen = 5.0 * (pitch - 0.48).clamp_min(0.0).square()
                if _os_r.environ.get("WLR_STAIR_V8_TAILCOM", "0") == "1":
                    # V8 tail-heavy (-21mm CoM): gate height rewards by forward velocity so backward hopping earns ZERO!
                    fwd_gate = ((velocity[:, 0] - 0.10) / 0.35).clamp(0.0, 1.0)
                    bwd_pen = pre_top * (14.0 * (-velocity[:, 0]).clamp_min(0.0).square() + 4.0 * (0.15 - velocity[:, 0]).clamp_min(0.0))
                    x_prog = pre_top * ((localx_s - 0.15) / 0.30).clamp(0.0, 1.0) * 14.0 * straight_gate
                    fwd_dx_v8 = dx.clamp(-0.04, 0.05) * (tilt < 1.00).float() * straight_gate
                    back_flip_pen = 5.0 * (-pitch - 0.55).clamp_min(0.0).square()
                    stairs = (
                        (pre_top * (28.0 * fwd_gate * (wheel_abs_z / step_h).clamp(0.0, 1.40) + 32.0 * air_mask * velocity[:, 0].clamp(0.0, 1.8)) * (tilt < 1.00).float() * straight_gate
                         + x_prog
                         + 24.0 * on_top_s * (tilt < 0.80).float()
                         + 50.0 * both_top_s * land_ok * straight_gate
                         + 45.0 * deep_top * level_top * straight_gate
                         + 18.0 * past_top * land_ok
                         + top_h_rew
                         - top_nose_rest_pen
                         - stall_pen
                         - bwd_pen
                         - nose_dive_pen
                         - back_flip_pen
                         - 12.0 * roll.square()
                         - 12.0 * heading.square()
                         - 0.50 * angular[:, 2].square()
                         - 3.0 * wheel_yaw_diff
                         - 2.0 * velocity[:, 1].square()
                         - 14.0 * lr_sym_s
                         - 0.08 * hip_da_s
                         - 0.03 * wheel_da_s
                         - 0.14 * angular[:, 1].square()
                         - 0.30 * angular[:, 0].square()).clamp_min(0.0)
                    ) * self.step_dt + 100.0 * d_peak_h * fwd_gate * straight_gate + (60.0 + 90.0 * air_mask) * fwd_dx_v8
                else:
                    back_flip_pen = 7.0 * (-pitch - 0.38).clamp_min(0.0).square()
                    stairs = (
                        (pre_top * (24.0 * (wheel_abs_z / step_h).clamp(0.0, 1.40) + 24.0 * air_mask * velocity[:, 0].clamp(0.0, 1.5)) * (tilt < 1.00).float() * straight_gate
                         + 24.0 * on_top_s * (tilt < 0.80).float()
                         + 50.0 * both_top_s * land_ok * straight_gate
                         + 45.0 * deep_top * level_top * straight_gate
                         + 18.0 * past_top * land_ok
                         + top_h_rew
                         - top_nose_rest_pen
                         - stall_pen
                         - nose_dive_pen
                         - back_flip_pen
                         - 12.0 * roll.square()
                         - 12.0 * heading.square()
                         - 0.50 * angular[:, 2].square()
                         - 3.0 * wheel_yaw_diff
                         - 2.0 * velocity[:, 1].square()
                         - 14.0 * lr_sym_s
                         - 0.08 * hip_da_s
                         - 0.03 * wheel_da_s
                         - 0.14 * angular[:, 1].square()
                         - 0.30 * angular[:, 0].square()).clamp_min(0.0)
                    ) * self.step_dt + 90.0 * d_peak_h * straight_gate + (35.0 + 55.0 * air_mask) * fwd_dx
                self.extras["log"]["StairJump/mean_x_m"] = localx_s.mean()
                self.extras["log"]["StairJump/max_x_m"] = localx_s.max()
                self.extras["log"]["StairJump/on_top_frac"] = on_top_s.mean()
                self.extras["log"]["StairJump/both_top_frac"] = both_top_s.mean()
                self.extras["log"]["StairJump/max_wheel_z_cm"] = wheel_abs_z.max() * 100.0
                self.extras["log"]["StairJump/mean_peak_z_cm"] = self._peak_wheel_clearance.mean() * 100.0
                self.extras["log"]["StairJump/mean_vx_m_s"] = velocity[:, 0].mean()
            else:
                stairs = (
                    2.0 * upright
                    + 2.0 * torch.exp(-((height - self.cfg.target_height) / 0.035).square())
                    + 6.0 * on_top_s
                    + 3.0 * near_edge * vz_up
                    + 3.0 * wheel_lift
                    - regularizer
                    - 2.0 * heading.square()
                    - 2.0 * velocity[:, 1].square()
                ) * self.step_dt + 15.0 * dx
        else:
            stairs = (upright + 2*torch.exp(-((height-self.cfg.target_height)/.025).square()) - 3 - regularizer - heading.square() - 2*velocity[:,1].square())*self.step_dt+10*dx
        if self.cfg.curriculum_stage.startswith("ground_c"):
            # Strictly positive survival + symmetric +X/-X velocity/yaw/height tracking + anti-jitter + L/R hip symmetry (100% suicide-proof)
            v_err = (velocity[:, 0] - self.commands[:, 0]).square()
            w_err = (angular[:, 2] - self.commands[:, 1]).square()
            h_err = (height - self.commands[:, 2]).square()
            da = (self.actions - self.last_actions).square().sum(dim=-1)
            hip_da = (self.actions[:, [0, 1, 3, 4]] - self.last_actions[:, [0, 1, 3, 4]]).square().sum(dim=-1)
            _dah = self.actions[:, [0, 1, 3, 4]] - self.last_actions[:, [0, 1, 3, 4]]
            fore_aft_da = (_dah[:, 0] + _dah[:, 1]).square() + (_dah[:, 2] + _dah[:, 3]).square()
            wheel_da = (self.actions[:, [2, 5]] - self.last_actions[:, [2, 5]]).square().sum(dim=-1)
            hip_sym = (self.actions[:, 0] - self.actions[:, 3]).square() + (self.actions[:, 1] - self.actions[:, 4]).square()
            is_straight = (self.commands[:, 1].abs() < 0.05).float()
            wheel_sym = is_straight * (self.actions[:, 2] + self.actions[:, 5]).square()
            _hv = self.robot.data.joint_vel[:, self.hip_ids]
            hip_vel = _hv.square().sum(dim=-1)
            fore_aft_vel = (_hv[:, 0] + _hv[:, 1]).square() + (_hv[:, 2] + _hv[:, 3]).square()
            leg_diff = ((_s[:, 0] - _s[:, 1]) / 0.02).square().clamp_max(4.0)
            import os as _os_bid
            _bidir_h = (_os_bid.environ.get("WLR_STAIRS_BIDIR", "0") == "1")
            h_rew = (
                10.0 * torch.exp(-h_err / 0.00025)
                + 10.0 * torch.exp(-h_err / 0.0015)
                - 40.0 * (height - self.commands[:, 2]).abs().clamp_max(0.10)
                if _bidir_h
                else (
                    4.5 * torch.exp(-h_err / 0.00020)
                    + 4.5 * torch.exp(-h_err / 0.0015)
                    - 120.0 * h_err.clamp_max(0.004)
                    if self.cfg.curriculum_stage in ("ground_c5_height", "ground_c7_terrain")
                    else 0.8 * torch.exp(-h_err / 0.0004)
                )
            )
            if self.cfg.curriculum_stage in ("ground_c5_height", "ground_c6_speed", "ground_c7_terrain"):
                # +21mm real CoM + dead-level pitch + anti-bobbing + strong linear velocity tracking (1.6x boost on -vx for c6_speed)
                is_slow = ((self.commands[:, 0].abs() < 0.05) & (self.commands[:, 1].abs() < 0.08)).float()
                level_rew = (
                    2.0 * torch.exp(-(pitch / math.radians(8.0)).square())
                    + 6.0 * torch.exp(-(pitch / math.radians(2.0)).square())
                ) * is_slow
                stop_rew = 2.0 * is_slow * torch.exp(-(velocity[:, 0].square() / 0.004 + angular[:, 2].square() / 0.02))
                q_hips = self.robot.data.joint_pos[:, self.hip_ids]
                fore_aft_pen = 0.0
                lr_joint_sym_pen = 8.0 * (
                    (q_hips[:, 0] - q_hips[:, 2]).square()
                    + (q_hips[:, 1] - q_hips[:, 3]).square()
                )
                hip_sym_w = 4.0
                hip_da_w = 4.00
                hip_vel_w = 1.50
                fore_aft_da_w = 5.0
                fore_aft_vel_w = 2.0
                wheel_da_w = 0.15
                wy_w = 0.25 + 0.65 * is_slow
                wx_w = 0.55
                is_tall = (self.commands[:, 2] > 0.175).float()
                import os as _os_v
                _bidir = (_os_v.environ.get("WLR_STAIRS_BIDIR", "0") == "1")
                pitch_w = (1.0 + (34.0 + 45.0 * is_tall) * is_slow) if _bidir else (1.0 + 34.0 * is_slow + 45.0 * is_tall)
                roll_w = 10.0
                v_abs = (velocity[:, 0] - self.commands[:, 0]).abs().clamp_max(1.2)
                is_neg_vx = (self.commands[:, 0] < -0.05).float()
                _neg_boost = float(_os_v.environ.get("WLR_NEGVX_BOOST", "0.6"))
                v_scale = (1.0 + _neg_boost * is_neg_vx) if self.cfg.curriculum_stage == "ground_c6_speed" else (1.0 + 1.2 * is_tall + _neg_boost * is_neg_vx)
                v_rew = v_scale * (6.0 * torch.exp(-v_err / 0.40) + 6.0 * torch.exp(-v_err / 0.03) - 6.0 * v_abs)
                stop_rew = stop_rew * (1.0 + 1.5 * is_tall)
                w_rew = 2.5 * torch.exp(-w_err / 0.16) + 2.5 * torch.exp(-w_err / 0.04)
            else:
                level_rew = 0.0
                stop_rew = 0.0
                fore_aft_pen = 0.0
                lr_joint_sym_pen = 0.0
                hip_sym_w = 0.80
                hip_da_w = 0.40
                hip_vel_w = 0.15
                fore_aft_da_w = 0.0
                fore_aft_vel_w = 0.0
                wheel_da_w = 0.0
                wy_w = 0.25
                wx_w = 0.30
                pitch_w = 1.5
                roll_w = 2.0
                v_rew = 2.5 * torch.exp(-v_err / 0.04)
                w_rew = 1.0 * torch.exp(-w_err / 0.10)
            step_rew = (
                1.5
                + v_rew
                + w_rew
                + h_rew
                + level_rew
                + stop_rew
                - fore_aft_pen
                - lr_joint_sym_pen
                - pitch_w * pitch.square()
                - roll_w * roll.square()
                - wy_w * angular[:, 1].square()
                - wx_w * angular[:, 0].square()
                - self.cfg.action_rate_penalty_weight * da
                - hip_da_w * hip_da
                - fore_aft_da_w * fore_aft_da
                - wheel_da_w * wheel_da
                - hip_sym_w * hip_sym
                - 3.0 * wheel_sym
                - hip_vel_w * hip_vel
                - fore_aft_vel_w * fore_aft_vel
                - 0.40 * leg_diff
            ).clamp_min(-2.5 if self.cfg.curriculum_stage in ("ground_c6_speed", "ground_c7_terrain") else 0.05)
            normal_reward = step_rew * self.step_dt - 3.0 * self.last_fallen.float()
            if self.cfg.curriculum_stage == "ground_c7_terrain":
                # Explicit obstacle-rolling progress reward on lanes 2..5 (anti-squat & anti-jump!)
                is_obs_lane = (self._env_obs_lane_id >= 2).float()
                cmd_sgn = torch.sign(self.commands[:, 0])
                prog_dx = (dx * cmd_sgn).clamp(-0.005, 0.020)
                no_squat = (height > 0.142).float()
                no_jump = (self.wheel_bottom_z().amin(-1) < 0.042).float()
                normal_reward = normal_reward + is_obs_lane * (35.0 * prog_dx * no_squat * no_jump)
        reward = torch.where(mode==0,normal_reward,torch.where(mode==1,recover,torch.where(mode==2,jump,stairs)))
        reward += 8*self.task_success.float()*(mode!=0)-2*self.last_fallen.float()*(mode!=0)-torch.where(mode==0,5.,25.)*self.last_invalid.float()
        reward -= 2*(self.reset_time_outs & ~self.task_success & (mode!=0)).float()
        for i,name in enumerate(MODE_NAMES):
            mask = mode==i
            self.extras["log"][f"FourMode/{name}_fraction"] = mask.float().mean()
            self.extras["log"][f"FourMode/{name}_success_events"] = (self.task_success & mask).sum().float()
        return reward

