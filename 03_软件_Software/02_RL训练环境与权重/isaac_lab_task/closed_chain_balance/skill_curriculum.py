"""Training lessons, not declarations that a checkpoint has mastered a skill."""
CLOSURE_LIMIT_MM = 1.1
STAGES = {
    "ground": dict(probabilities=(1., 0., 0., 0.), speed=.05, tilt=(0., 0.), jump=.03, stair=.02, recovery_scope="easy"),
    "ground_real_dr": dict(probabilities=(1., 0., 0., 0.), speed=.75, tilt=(0., 0.), jump=.03, stair=.02, recovery_scope="easy"),
    "ground_c1_020": dict(probabilities=(1., 0., 0., 0.), speed=.20, tilt=(0., 0.), jump=.03, stair=.02, recovery_scope="easy"),
    "ground_c2_035": dict(probabilities=(1., 0., 0., 0.), speed=.35, tilt=(0., 0.), jump=.03, stair=.02, recovery_scope="easy"),
    "ground_c3_050": dict(probabilities=(1., 0., 0., 0.), speed=.50, tilt=(0., 0.), jump=.03, stair=.02, recovery_scope="easy"),
    "ground_c4_polish": dict(probabilities=(1., 0., 0., 0.), speed=.50, tilt=(0., 0.), jump=.03, stair=.02, recovery_scope="easy"),
    "ground_c5_height": dict(probabilities=(1., 0., 0., 0.), speed=.85, tilt=(0., 0.), jump=.03, stair=.02, recovery_scope="easy"),
    "ground_c6_speed": dict(probabilities=(1., 0., 0., 0.), speed=.85, tilt=(0., 0.), jump=.03, stair=.02, recovery_scope="easy"),
    "ground_c7_terrain": dict(probabilities=(1., 0., 0., 0.), speed=.85, tilt=(0., 0.), jump=.03, stair=.024, recovery_scope="easy"),
    "recover_easy": dict(probabilities=(.35, .65, 0., 0.), speed=.05, tilt=(.45, .9), jump=.03, stair=.02, recovery_scope="easy"),
}
STAGES["recover_folded_pitch"]=dict(probabilities=(.35,.65,0.,0.),speed=.05,tilt=(1.57079633,1.57079633),jump=.15,stair=.15,recovery_scope="full",recovery_poses=("front_prone","back_supine"))
_jump_targets=[]
for name,height in (("jump_small",.03),("jump_05",.05),("jump_08",.08),("jump_10",.10),("jump_12",.12),("jump_15",.15)):
    _jump_targets.append(height)
    STAGES[name]=dict(probabilities=(0.,.20,.80,0.),speed=.05,tilt=(.45,.9),jump=height,stair=.02,recovery_scope="easy",jump_standing_start=True,jump_filter_wheels=False)
    STAGES[name]['jump_targets']=tuple(_jump_targets)
    if height>=.08:
        STAGES[name].update(jump_preload_height=.132,jump_push_min_duration=.04,
            jump_landing_wheel_smoothing_min_height=.08,jump_landing_wheel_alpha=.60,jump_landing_wheel_delta=.40,
            jump_landing_hip_smoothing_min_height=.08,jump_landing_hip_alpha=.60,jump_landing_hip_delta=.04,
            jump_landing_hip_symmetry_min_height=.08,
            jump_high_air_hip_alpha=.25,jump_high_air_hip_delta=.08,
            jump_landing_stiffness=30.,jump_landing_damping=6.)
for name,height in (("stairs_small",.02),("stairs_03",.03),("stairs_05",.05),("stairs_08",.08),("stairs_10",.10),("stairs_12",.12),("stairs_15",.15)):
    STAGES[name]=dict(probabilities=(0.,.20,0.,.80),speed=.05,tilt=(.45,.9),jump=.15,stair=height,recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
for name,height in (("stairs_down_04",.04),("stairs_down_08",.08),("stairs_down_12",.12),("stairs_down_16",.16)):
    STAGES[name]=dict(probabilities=(0.,0.,0.,1.0),speed=.05,tilt=(.45,.9),jump=.15,stair=height,stairs_direction="down",recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["stairs_down15_1to3"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=.45,tilt=(.45,.9),jump=.15,stair=.15,step_width=.15,
    stairs_direction="down",multi_down_lanes=(1,2,3),multi_down_y=(-1.8,0.0,1.8),
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["stairs_down08_1to9"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=.45,tilt=(.45,.9),jump=.15,stair=.08,step_width=.15,
    stairs_direction="down",multi_down_lanes=(1,3,6,9),multi_down_y=(-2.25,-0.75,0.75,2.25),
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["stairs_down12_1to9"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=.45,tilt=(.45,.9),jump=.15,stair=.12,step_width=.15,
    stairs_direction="down",multi_down_lanes=(1,3,6,9),multi_down_y=(-2.25,-0.75,0.75,2.25),
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["stairs_down15_1to9"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=.45,tilt=(.45,.9),jump=.15,stair=.15,step_width=.15,
    stairs_direction="down",multi_down_lanes=(1,3,6,9),multi_down_y=(-2.25,-0.75,0.75,2.25),
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["stairs_down15_rev_1to9"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=.45,tilt=(.45,.9),jump=.15,stair=.15,step_width=.15,
    stairs_direction="down",stairs_reverse=True,multi_down_lanes=(1,3,6,9),multi_down_y=(-2.25,-0.75,0.75,2.25),
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["stairs_down19_rev_1step"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=.45,tilt=(.45,.9),jump=.15,stair=.19,step_width=.25,
    stairs_direction="down",stairs_reverse=True,multi_down_lanes=(1,1,1,1),multi_down_y=(-2.25,-0.75,0.75,2.25),
    down_spawn_dx=0.14,down_land_bonus=True,
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["stairs_down19_fwd_1step"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=.45,tilt=(.45,.9),jump=.15,stair=.19,step_width=.25,
    stairs_direction="down",stairs_reverse=False,multi_down_lanes=(1,1,1,1),multi_down_y=(-2.25,-0.75,0.75,2.25),
    down_spawn_dx=0.14,down_land_bonus=True,strict_down=True,
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["ramp_fly_v1"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=1.20,tilt=(.45,.9),jump=.15,stair=.30,
    ramp_lanes=((15.0,0.20),(20.0,0.30),(25.0,0.40)),ramp_y=(-2.0,0.0,2.0),
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["ramp_fly_v2"]=dict(
    probabilities=(0.,0.,0.,1.0),speed=0.95,tilt=(.45,.9),jump=.15,stair=.25,
    ramp_lanes=((15.0,0.12),(18.0,0.18),(20.0,0.25)),ramp_y=(-2.0,0.0,2.0),
    recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
for name,height in (("stairs_1step_08",.08),("stairs_1step_12",.12),("stairs_1step_15",.15)):
    STAGES[name]=dict(probabilities=(0.,0.,0.,1.0),speed=.25,tilt=(.45,.9),jump=.15,stair=height,num_steps=1,recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
for name,height in (("stairs_up_03",.03),("stairs_up_05",.05),("stairs_up_08",.08),("stairs_up_12",.12),("stairs_up_15",.15)):
    STAGES[name]=dict(
        probabilities=(0.,0.,0.,1.0),speed=.45,tilt=(.45,.9),jump=.15,stair=height,
        num_steps=3,step_width=.26,stairs_climb_v2=True,
        recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
for name,height in (("obs_fwd_012",.012),("obs_fwd_020",.020),("obs_fwd_025",.025),("obs_fwd_030",.030),("obs_fwd_045",.045),("obs_fwd_065",.065)):
    STAGES[name]=dict(
        probabilities=(0.,0.,0.,1.0),speed=.48,tilt=(.45,.9),jump=.15,stair=height,
        obs_fwd_lanes=("flat","narrow_bar","sym_bump","step_up"),
        obs_fwd_y=(-2.25,-0.75,0.75,2.25),
        stairs_reverse=True,
        recovery_scope="easy",stairs_standing_start=True,stairs_target_slew_rate=12.)
STAGES["recover_full"]=dict(probabilities=(.35,.65,0.,0.),speed=.05,tilt=(.47558,.54518),jump=.15,stair=.15,recovery_scope="full",recovery_poses=("front_prone","back_supine"))
STAGES["joint"]=dict(probabilities=(.40,.20,.20,.20),speed=.10,tilt=(.47558,.54518),jump=.15,stair=.15,recovery_scope="full",recovery_poses=("front_prone","back_supine"),jump_standing_start=True,jump_filter_wheels=False,jump_preload_height=.132,jump_push_min_duration=.04,jump_landing_wheel_smoothing_min_height=.08,jump_landing_wheel_alpha=.60,jump_landing_wheel_delta=.40)
STAGES['recover_back_supine']=dict(probabilities=(.35,.65,0.,0.),speed=.05,tilt=(1.57079633,1.57079633),jump=.15,stair=.15,recovery_scope='full',recovery_poses=('back_supine',))
for _name in ('recover_folded_pitch','recover_back_supine','recover_full','joint'):
    STAGES[_name]['recovery_poses']=tuple(pose for pose in STAGES[_name]['recovery_poses'] if pose!='inverted')
    STAGES[_name]['tilt']=(.47558,.54518) # Geometry-fitted wheel/chassis supports; actual angles live in cfg.
STAGES['recover_posture']=dict(STAGES['recover_folded_pitch'],posture_refine=True)
STAGES['recover_level6']=dict(STAGES['recover_folded_pitch'],posture_refine=True,
    posture_tilt_deg=6.,posture_reward_width_deg=8.,posture_height_tolerance=.01,
    posture_hold_s=.4,posture_angular_limit=.6,posture_speed_limit=.15,posture_height_reward_weight=0.)
STAGES['recover_level45']=dict(STAGES['recover_level6'],posture_tilt_deg=4.5,posture_reward_width_deg=5.,posture_hold_s=.7)
STAGES['recover_standing']=dict(STAGES['recover_posture'],recovery_target_slew_rate=8.)
STAGES['recover_standing_handoff']=dict(STAGES['recover_posture'],recovery_target_slew_rate=12.,recovery_target_slew_phase=1)
STAGES['recover_standing_hold']=dict(STAGES['recover_standing_handoff'],standing_posture_compensation=True)
STAGES['recover_inverted']=dict(STAGES['recover_standing_hold'],probabilities=(0.,1.,0.,0.),recovery_poses=('inverted',))
STAGES['recover_standing_latched']=dict(STAGES['recover_standing_hold'],standing_latch=True)
STAGES['recover_standing_settled']=dict(STAGES['recover_standing_latched'],posture_speed_limit=.02)
for _name,_lesson in STAGES.items():
    if _name.startswith(('jump_','stairs_')) or _name=='joint':
        _lesson['posture_refine']=True
        _lesson['recovery_scope']='full'
        _lesson['recovery_poses']=('front_prone','back_supine')
# Legacy/failed refinement stages remain addressable for reproducibility, but
# the active route no longer retrains the wheel-air or failed PPO lessons.
STAGE_ORDER = ('ground','recover_folded_pitch','recover_standing_hold',*tuple(name for name in STAGES if name.startswith(('jump_','stairs_'))),'joint')
MODE_NAMES = ("normal", "recover", "jump", "stairs")


def passed(report, stage):
    """Require actual outcomes, both recovery signs, and ordinary tracking."""
    for mode, probability in enumerate(STAGES[stage]["probabilities"]):
        if not probability:
            continue
        row = report[MODE_NAMES[mode]]
        if row["episodes"] < 8 or row["success_rate"] < (.90 if mode == 0 else .80):
            return False
        if row["invalid_episodes"] or row["closure_peak_mm"] > CLOSURE_LIMIT_MM:
            return False
        if mode and (row.get("first_episodes",0)<8 or row.get("first_episode_success_rate",0.)<.8):
            return False
        if mode == 0 and (row["speed_mae"] > .025 or row["yaw_mae"] > .03 or row["height_mae"] > .004):
            return False
        if mode == 0 and (row["difference_mae"] > .002 or row["stagger_mae"] > .003):
            return False
        if mode == 2:
            successful_events=[event for event in row.get("height_events",[]) if event.get("success")]
            if not successful_events or len(successful_events)<row["successes"]:
                return False
            if row.get("successful_max_backward_pitch_deg", row.get("max_backward_pitch_deg", 180.)) > 20.:
                return False
            if any(event.get("backward_pitch_deg", 180.) > 20. for event in successful_events):
                return False
            if any(event.get("stable_s",0.)<.5 or event.get("tilt_rad", 0.) >= 0.0872664626 for event in successful_events):
                return False
            clearance=row.get("successful_clearance_min_m")
            if clearance is None or clearance<STAGES[stage]["jump"]:
                return False
            if abs(row.get("target_wheel_clearance_m",-1.)-STAGES[stage]["jump"])>1e-6:
                return False
            if 'goal_groups' in row:
                for target in STAGES[stage].get('jump_targets',(STAGES[stage]['jump'],)):
                    group=row['goal_groups'].get(f'{target:.3f}',{})
                    if group.get('episodes',0)<8 or group.get('success_rate',0.)<.8:
                        return False
                    if group.get('first_episodes',0)<8 or group.get('first_episode_success_rate',0.)<.8:
                        return False
        if mode == 3 and abs(row.get("target_step_height_m",-1.)-STAGES[stage]["stair"])>1e-6:
            return False
        if mode == 1:
            sides = ("positive", "negative") if STAGES[stage]["recovery_scope"] == "easy" else ()
            for side in sides:
                if row[side]["episodes"] < 4 or row[side]["success_rate"] < .70:
                    return False
                if row[side].get("first_episodes",0)<4 or row[side].get("first_episode_success_rate",0.)<.7:
                    return False
            if STAGES[stage]["recovery_scope"]=="full":
                for pose in STAGES[stage]["recovery_poses"]:
                    group=row.get("pose_groups",{}).get(pose,{})
                    if group.get("episodes",0)<4 or group.get("success_rate",0.)<.70:
                        return False
                    if group.get("first_episodes",0)<4 or group.get("first_episode_success_rate",0.)<.70:
                        return False
    return True

