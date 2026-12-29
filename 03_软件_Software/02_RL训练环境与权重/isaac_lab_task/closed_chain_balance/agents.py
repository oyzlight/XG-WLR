"""PPO baseline for the six-action closed-chain balance task."""
from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg
from isaaclab_rl.rsl_rl.symmetry_cfg import RslRlSymmetryCfg


@configclass
class ClosedChainBalancePPOCfg(RslRlOnPolicyRunnerCfg):
    seed = 42
    num_steps_per_env = 32
    max_iterations = 100
    save_interval = 25
    experiment_name = "closed_chain_balance"
    obs_groups = {"policy": ["policy"], "critic": ["critic"]}
    clip_actions = 1.0
    policy = RslRlPpoActorCriticCfg(
        init_noise_std=0.35,
        noise_std_type="log",
        actor_obs_normalization=True,
        critic_obs_normalization=True,
        actor_hidden_dims=[128, 64],
        critic_hidden_dims=[128, 64],
        activation="elu",
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2,
        entropy_coef=0.005, num_learning_epochs=5, num_mini_batches=4,
        learning_rate=3e-4, schedule="adaptive", gamma=0.99, lam=0.95,
        desired_kl=0.01, max_grad_norm=1.0,
    )


@configclass
class WlrClosedChainFlatTrackingPPOCfg(ClosedChainBalancePPOCfg):
    experiment_name = "wlr_closed_chain_flat_tracking_200hz"
    max_iterations = 300


@configclass
class WlrClosedChainHipResidualPPOCfg(ClosedChainBalancePPOCfg):
    # The environment smoothly bounds leg actions before applying them.
    clip_actions = None

    def __post_init__(self):
        super().__post_init__()
        self.algorithm.entropy_coef = 0.002


@configclass
class WlrClosedChainHeightMirrorPPOCfg(WlrClosedChainHipResidualPPOCfg):
    def __post_init__(self):
        super().__post_init__()
        self.algorithm.symmetry_cfg = RslRlSymmetryCfg(
            use_data_augmentation=True,
            use_mirror_loss=True,
            mirror_loss_coeff=0.1,
            data_augmentation_func="robot_lab.tasks.direct.closed_chain_balance.symmetry:augment_wlr",
        )


@configclass
class WlrClosedChainTurnFocusPPOCfg(WlrClosedChainHeightMirrorPPOCfg):
    def __post_init__(self):
        super().__post_init__()
        self.algorithm.symmetry_cfg.mirror_loss_coeff = 0.5


@configclass
class WlrGroundCommandsPPOCfg(WlrClosedChainTurnFocusPPOCfg):
    def __post_init__(self):
        super().__post_init__()
        self.algorithm.learning_rate = 1e-5
        self.algorithm.schedule = "fixed"
        self.algorithm.num_learning_epochs = 3
        self.algorithm.clip_param = 0.1
        self.algorithm.max_grad_norm = 0.5
        self.algorithm.symmetry_cfg.mirror_loss_coeff = 0.1
        # During function-preserving history migration the inherited policy is
        # not yet equivariant. Mirrored transitions are not on-policy samples.
        # Train both command signs physically before re-enabling symmetry.
        self.algorithm.symmetry_cfg.use_data_augmentation = False
        self.algorithm.symmetry_cfg.use_mirror_loss = False


@configclass
class WlrGroundCommandsFocusPPOCfg(WlrGroundCommandsPPOCfg):
    def __post_init__(self):
        super().__post_init__()
        self.algorithm.learning_rate = 2e-5


@configclass
class WlrGroundCommandsExplorePPOCfg(WlrGroundCommandsFocusPPOCfg):
    def __post_init__(self):
        super().__post_init__()
        self.algorithm.entropy_coef = 0.005


@configclass
class WlrGroundPrecisionPPOCfg(WlrGroundCommandsPPOCfg):
    def __post_init__(self):
        super().__post_init__()
        self.algorithm.learning_rate = 2e-5
        self.algorithm.gamma = .995
        # Regularize the mean action only; PPO transitions remain on-policy.
        self.algorithm.symmetry_cfg.use_data_augmentation = False
        self.algorithm.symmetry_cfg.use_mirror_loss = True
        self.algorithm.symmetry_cfg.mirror_loss_coeff = .05


@configclass
class WlrGroundRetunePPOCfg(WlrGroundCommandsPPOCfg):
    def __post_init__(self):
        super().__post_init__()
        self.algorithm.learning_rate = 5e-6
        self.algorithm.gamma = .995
        self.algorithm.symmetry_cfg = None


@configclass
class WlrFourModePPOCfg(WlrGroundRetunePPOCfg):
    def __post_init__(self):
        super().__post_init__()
        from .four_mode_policy import register_policy
        register_policy()
        self.policy.class_name = "FourModeActorCritic"
        self.experiment_name = "wlr_four_mode"

