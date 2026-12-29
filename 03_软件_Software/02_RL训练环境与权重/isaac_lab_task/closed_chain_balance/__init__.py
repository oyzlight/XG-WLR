"""Closed-chain wheel-leg tasks."""
import gymnasium as gym

gym.register(
    id="RobotLab-WLR-ClosedChain-FourMode-Skills-Direct-v0",
    entry_point=f"{__name__}.four_mode_skills:WlrFourModeSkillsEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.four_mode_skills:WlrFourModeSkillsCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrFourModePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-FourMode-Normal-Direct-v0",
    entry_point=f"{__name__}.four_mode_env:WlrFourModeNormalEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.four_mode_env:WlrFourModeNormalCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrFourModePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-Joint-Direct-v0",
    entry_point=f"{__name__}.joint_commands:WlrOHeightJointEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.joint_commands:WlrOHeightJointCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundRetunePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-Speed010-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightWheelRepairEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightSpeed010Cfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundRetunePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-GroundPosePrecision-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightWheelRepairEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightGroundPosePrecisionCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundRetunePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-GroundRetune-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightWheelRepairEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightGroundRetuneCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundRetunePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-GroundPrecision-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightWheelRepairEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightGroundPrecisionCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundPrecisionPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-GroundRehearsal-HeightFix-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightWheelRepairEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightGroundRehearsalHeightFixCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-GroundRehearsal-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightWheelRepairEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightGroundRehearsalCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-WheelRepair-Coordinated-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightWheelRepairEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightWheelRepairCoordinatedCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-WheelRepair-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightWheelRepairEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightWheelRepairCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-Response-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightConsolidationEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightResponseCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-SpeedPrecision-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightConsolidationEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightSpeedPrecisionCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-Compensated-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightCompensatedEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightCompensatedCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-History-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Ground-Commands-Explore-Direct-v0",
    entry_point=f"{__name__}.ground_commands:WlrGroundCommandsEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.ground_commands:WlrGroundCommandsExploreCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsExplorePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Ground-Commands-Focus-Direct-v0",
    entry_point=f"{__name__}.ground_commands:WlrGroundCommandsEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.ground_commands:WlrGroundCommandsFocusCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsFocusPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Ground-Commands-History-Direct-v0",
    entry_point=f"{__name__}.ground_commands:WlrGroundCommandsEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.ground_commands:WlrGroundCommandsCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Height-Feedback-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainHeightFeedbackEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainHeightFeedbackCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainTurnFocusPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Alignment-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainTurnFocusEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainAlignmentCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainTurnFocusPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Turn-Smooth-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainTurnFocusEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainTurnSmoothCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainTurnFocusPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Height-Pilot-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainHeightPilotEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainHeightPilotCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainTurnFocusPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Turn-Focus-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainTurnFocusEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainTurnFocusCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainTurnFocusPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Height-Focus-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainHeightMotionEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainHeightFocusCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainHeightMirrorPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Height-Motion-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainHeightMotionEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainHeightMotionCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainHeightMirrorPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-HipResidual-Turn-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainSpeedCurriculumEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainHipResidualTurnCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainHipResidualPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Speed-HipResidual-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainSpeedCurriculumEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainHipResidualCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainHipResidualPPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Speed-Curriculum-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainSpeedCurriculumEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainSpeedCurriculumCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:ClosedChainBalancePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Turn-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainFlatTrackingEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainTurnCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:ClosedChainBalancePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-LowSpeed-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainFlatTrackingEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainLowSpeedCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:ClosedChainBalancePPOCfg",
    },
)

gym.register(
    id="RobotLab-ClosedChain-Stand-Direct-v0",
    entry_point=f"{__name__}.balance_env:ClosedChainBalanceEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:ClosedChainBalanceCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:ClosedChainBalancePPOCfg",
    },
)

gym.register(
    id="RobotLab-ClosedChain-Stand-Kinematics-Direct-v0",
    entry_point=f"{__name__}.balance_env:ClosedChainBalanceEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:ClosedChainKinematicsCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:ClosedChainBalancePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Stand-Direct-v0",
    entry_point=f"{__name__}.balance_env:ClosedChainBalanceEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainBalanceCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:ClosedChainBalancePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Stationary-Balance-Direct-v0",
    entry_point=f"{__name__}.balance_env:ClosedChainBalanceEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainStationaryBalanceCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:ClosedChainBalancePPOCfg",
    },
)

gym.register(
    id="RobotLab-WLR-ClosedChain-Flat-Tracking-Direct-v0",
    entry_point=f"{__name__}.balance_env:WlrClosedChainFlatTrackingEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.balance_env:WlrClosedChainFlatTrackingCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrClosedChainFlatTrackingPPOCfg",
    },
)



gym.register(
    id="RobotLab-WLR-ClosedChain-OHeight-Consolidation-Direct-v0",
    entry_point=f"{__name__}.o_height_commands:WlrOHeightConsolidationEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.o_height_commands:WlrOHeightConsolidationCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agents:WlrGroundCommandsPPOCfg",
    },
)
