"""Single-Actor four-task protocol and legacy-prefix-preserving normalization."""
from enum import IntEnum
import copy
import math
import torch
from torch import nn
from torch.distributions import Normal
from rsl_rl.modules import ActorCritic
from rsl_rl.networks import EmpiricalNormalization


class TaskMode(IntEnum):
    NORMAL = 0
    RECOVER = 1
    JUMP = 2
    STAIRS = 3


VERSION = "wlr_four_mode_v2"
SKILL_NORMALIZATION_VERSION = "grounded_recovery_legacy_clip_v4"
LEGACY_ACTOR_DIM = 175
LEGACY_CRITIC_DIM = 41
CONDITION_DIM = 11
ACTOR_DIM = LEGACY_ACTOR_DIM + CONDITION_DIM
CRITIC_DIM = LEGACY_CRITIC_DIM + CONDITION_DIM
CONDITION_NAMES = (
    "mode_normal", "mode_recover", "mode_jump", "mode_stairs",
    "phase_0", "phase_1", "phase_2", "phase_3",
    "phase_progress", "jump_height_target", "task_aux",
)
TASK_PHASES = {
    "normal": [],
    "recover": ["orient", "support", "rise", "settle"],
    "jump": ["preload", "push", "flight", "landing"],
    "stairs": ["approach", "lift", "transfer", "settle"],
}


def pack_conditions(mode, phase, progress, jump_height, heading_error, full_recovery=None):
    if not ((mode >= 0) & (mode < 4)).all():
        raise ValueError("Task mode must be NORMAL/RECOVER/JUMP/STAIRS")
    if not ((phase >= -1) & (phase < 4)).all():
        raise ValueError("Phase must be inactive (-1) or one of four task phases")
    if not ((mode != TaskMode.NORMAL) | (phase == -1)).all():
        raise ValueError("Normal mode has no discrete task phase")
    for value in (progress, jump_height, heading_error):
        if not torch.isfinite(value).all():
            raise ValueError("Nonfinite task condition")
    if not ((progress >= 0) & (progress <= 1)).all() or not (jump_height >= 0).all():
        raise ValueError("Invalid task progress or target jump height")
    dtype = progress.dtype
    mode_bits = torch.nn.functional.one_hot(mode.long(), 4).to(dtype)
    phase_bits = torch.nn.functional.one_hot(phase.clamp_min(0).long(), 4).to(dtype) * (phase >= 0)[..., None]
    heading = torch.atan2(heading_error.sin(), heading_error.cos()) / math.pi
    # Actor column 185 was zero in approved ordinary/recovery checkpoints.
    # Keep those tasks independent of the newly trained jump clock.
    auxiliary=torch.where(mode==TaskMode.JUMP,progress*(phase>=0),torch.where(mode==TaskMode.STAIRS,heading,0.))
    if full_recovery is not None:auxiliary=torch.where(mode==TaskMode.RECOVER,full_recovery.to(dtype),auxiliary)
    return torch.cat((mode_bits, phase_bits, (progress*(phase >= 0))[..., None],
                      (jump_height*((mode == TaskMode.JUMP)|(mode==TaskMode.STAIRS))*10)[..., None], auxiliary[..., None]), -1)


class FrozenPrefixNormalizer(nn.Module):
    """Keep learned legacy statistics; conditions already have fixed scaling."""
    def __init__(self, prefix_dim):
        super().__init__()
        self.prefix_dim = prefix_dim
        self.prefix = EmpiricalNormalization(prefix_dim)
        center=torch.zeros(35)
        scale=torch.ones(35)
        scale[:3]=4.;scale[3:5]=2.
        center[[8,27,28,29]]=16.13
        scale[6]=20.;scale[7]=10.;scale[8]=2.;scale[9:13]=5.
        scale[13:19]=2.
        scale[19:25]=2.;scale[[19,20,22,23]]=.5
        scale[25]=5.;scale[26]=2.5
        scale[27:34]=.2
        scale[34]=5.
        if prefix_dim==LEGACY_ACTOR_DIM:
            center=center.repeat(5);scale=scale.repeat(5)
        elif prefix_dim==LEGACY_CRITIC_DIM:
            center=torch.cat((center,torch.tensor([0.,0.,0.,.1613,0.,0.])))
            scale=torch.cat((scale,torch.tensor([2.,2.,2.,5.,1.,1.])))
        else:
            raise ValueError("Unknown legacy feature layout")
        self.register_buffer("skill_center",center,persistent=False)
        self.register_buffer("skill_scale",scale,persistent=False)

    def forward(self, values):
        legacy = self.prefix(values[..., :self.prefix_dim])
        # Ground-only variance can be tiny: applying those statistics to falls
        # destroys angle magnitudes and saturates motors. Skills use fixed
        # physical scales; ordinary inference keeps its exact learned mapping.
        normal = values[..., self.prefix_dim] > .5
        recovery = values[..., self.prefix_dim+1] > .5
        skill=((values[...,:self.prefix_dim]-self.prefix.mean)*self.skill_scale).clamp(-10.,10.)
        # The corrected wheel-grounded front/rear poses lie inside the already
        # learned small-tilt basin. Preserve its normalization for warm-starting.
        legacy = torch.where(normal[..., None], legacy, torch.where(recovery[...,None],legacy.clamp(-10.,10.),skill))
        return torch.cat((legacy, values[...,self.prefix_dim:]), -1)

    def update(self, values):
        pass


class ModeGainActor(nn.Module):
    """One shared encoder/decoder with a small mode-conditioned feature gain."""
    def __init__(self, network):
        super().__init__()
        self.network=network
        self.mode_gain=nn.Parameter(torch.zeros(4,network[0].out_features))
        # Low-rank, mode-gated correction of the shared first layer. All modes
        # still use the same nonlinear encoder and the same six-action decoder.
        self.mode_down=nn.Parameter(torch.randn(network[0].in_features,32)*.02)
        self.mode_up=nn.Parameter(torch.zeros(32,network[0].out_features))
        # Height-local adapters preserve already accepted lower jump targets.
        # Inputs/actions remain 186/6 and all targets share the same MLP decoder.
        self.register_buffer('jump_heights',torch.tensor([.3,.5,.8,1.,1.2,1.5]))
        self.jump_height_down=nn.Parameter(torch.randn(network[0].in_features,40)*.02)
        self.jump_height_up=nn.Parameter(torch.zeros(40,network[0].out_features))
        self.jump_height_gain=nn.Parameter(torch.zeros(5,network[0].out_features))
        self.register_buffer('jump_prepare_min_height',torch.tensor(1e6))
        self.jump_prepare_down=nn.Parameter(torch.randn(network[0].in_features,8)*.02)
        self.jump_prepare_up=nn.Parameter(torch.zeros(8,network[0].out_features))
        self.jump_prepare_gain=nn.Parameter(torch.zeros(network[0].out_features))

    def forward(self, values):
        mode=values[...,175:179]
        hidden=values
        projected=values@self.mode_down
        grouped=torch.stack((projected[...,0:8],projected[...,8:16],projected[...,16:24],projected[...,24:32]),dim=-2)
        adapter_mode=mode.clone()
        adapter_mode[...,1]=adapter_mode[...,1]*(values[...,-1]>.5)
        correction=(grouped*adapter_mode[...,None]).flatten(-2)@self.mode_up
        height=values[...,184]
        left=self.jump_heights[:-1];center=self.jump_heights[1:]
        right=torch.cat((self.jump_heights[2:],self.jump_heights[-1:]+.3))
        rising=(height[...,None]-left)/(center-left)
        falling=(right-height[...,None])/(right-center)
        # Suppress rounding-sized leakage into the next height's adapter.
        basis=((torch.minimum(rising,falling).clamp(0,1)-1e-5)/(1-1e-5)).clamp(0,1)*mode[...,2:3]
        height_features=(values@self.jump_height_down).unflatten(-1,(5,8))
        correction=correction+(height_features*basis[...,None]).flatten(-2)@self.jump_height_up
        preparation=mode[...,2]*(height>=self.jump_prepare_min_height-1e-5)*(values[...,182]+values[...,181]*((values[...,183]-.4)/.35).clamp(0,1))
        correction=correction+((values@self.jump_prepare_down)*preparation[...,None])@self.jump_prepare_up
        for index,layer in enumerate(self.network):
            hidden=layer(hidden)
            if index==0:
                hidden=hidden+correction
            if index==1:
                hidden=hidden*(1.+mode@self.mode_gain+basis@self.jump_height_gain+preparation[...,None]*self.jump_prepare_gain)
        return hidden

    @torch.jit.unused
    def __getitem__(self,index):
        return self.network[index]

    @torch.jit.unused
    def __iter__(self):
        return iter(self.network)


class FourModeActorCritic(ActorCritic):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        if self.actor[0].in_features != ACTOR_DIM or self.critic[0].in_features != CRITIC_DIM:
            raise ValueError("Four-mode observation dimensions do not match the protocol")
        self.actor_obs_normalizer = FrozenPrefixNormalizer(LEGACY_ACTOR_DIM)
        self.critic_obs_normalizer = FrozenPrefixNormalizer(LEGACY_CRITIC_DIM)
        self.actor_obs_normalization = True
        self.critic_obs_normalization = True
        self.actor=ModeGainActor(self.actor)
        self.skill_noise_multiplier = 1.0
        self.skill_noise_mode = -1

    def load_state_dict(self,state_dict,strict=True):
        legacy=not any(key.startswith('actor.network.') for key in state_dict)
        migrated=legacy or 'actor.mode_down' not in state_dict or 'actor.jump_height_down' not in state_dict
        if legacy:
            state_dict={('actor.network.'+key[6:] if key.startswith('actor.') else key):value for key,value in state_dict.items()}
            state_dict['actor.mode_gain']=torch.zeros_like(self.actor.mode_gain)
        if 'actor.mode_down' not in state_dict:
            state_dict=dict(state_dict)
            state_dict['actor.mode_down']=self.actor.mode_down.detach().clone()
            state_dict['actor.mode_up']=self.actor.mode_up.detach().clone()
        state_dict=dict(state_dict)
        for name in ('jump_heights','jump_height_down','jump_height_up','jump_height_gain','jump_prepare_min_height','jump_prepare_down','jump_prepare_up','jump_prepare_gain'):
            state_dict.setdefault('actor.'+name,getattr(self.actor,name).detach().clone())
        super().load_state_dict(state_dict,strict=strict)
        # A new parameter invalidates old Adam groups; weights are preserved.
        return not migrated

    def _update_distribution(self, obs):
        super()._update_distribution(obs)
        if self.skill_noise_multiplier != 1.0:
            selected=(obs[...,175:176]<.5) if self.skill_noise_mode<0 else (obs[...,175+self.skill_noise_mode:176+self.skill_noise_mode]>.5)
            multiplier=torch.where(selected,self.skill_noise_multiplier,1.)
            self.distribution=Normal(self.distribution.mean,self.distribution.stddev*multiplier)


def register_policy():
    # This installed RSL-RL release resolves policy names in the runner module.
    import rsl_rl.runners.on_policy_runner as runtime
    runtime.FourModeActorCritic = FourModeActorCritic


def migrate_checkpoint(checkpoint, source_label=""):
    old = checkpoint["model_state_dict"]
    if old["actor.0.weight"].shape[1] != LEGACY_ACTOR_DIM or old["critic.0.weight"].shape[1] != LEGACY_CRITIC_DIM:
        raise ValueError("Expected a legacy 175-input Actor / 41-input Critic checkpoint")
    new = {}
    for key, value in old.items():
        if key in ("actor.0.weight", "critic.0.weight"):
            new[key] = torch.cat((value.clone(), value.new_zeros(value.shape[0], CONDITION_DIM)), -1)
        elif key.startswith("actor_obs_normalizer."):
            new[key.replace("actor_obs_normalizer.", "actor_obs_normalizer.prefix.", 1)] = value.clone()
        elif key.startswith("critic_obs_normalizer."):
            new[key.replace("critic_obs_normalizer.", "critic_obs_normalizer.prefix.", 1)] = value.clone()
        else:
            new[key] = value.clone()
    result = copy.deepcopy(checkpoint)
    result["model_state_dict"] = new
    if "optimizer_state_dict" in result:
        # Old first-layer Adam moments have incompatible input widths.
        result["optimizer_state_dict"]["state"] = {}
    infos = copy.deepcopy(checkpoint.get("infos") or {})
    profile = infos.setdefault("wlr_profile", {})
    profile.update(task="RobotLab-WLR-ClosedChain-FourMode-Normal-Direct-v0",
                   speed_limit=float(profile.get("speed_limit", .05)),
                   mode_protocol=VERSION, available_task_modes=[0])
    infos["four_mode_migration"] = dict(source=source_label, actor_dim=ACTOR_DIM,
                                       critic_dim=CRITIC_DIM, appended_conditions=CONDITION_DIM,
                                       optimizer_moments_reset=True, available_modes=["normal"])
    result["infos"] = infos
    return result
