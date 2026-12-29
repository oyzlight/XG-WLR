"""Frozen recovery policy plus a bounded standing-only residual in one Actor."""
import torch
from torch import nn
from .four_mode_policy import FourModeActorCritic


class RawNormalizer(nn.Identity):
    def update(self, values):
        pass


class StandingResidualActor(nn.Module):
    def __init__(self, base, normalizer):
        super().__init__()
        self.base=base
        self.normalizer=normalizer
        self.standing=nn.Sequential(nn.Linear(192,64),nn.ELU(),nn.Linear(64,6))
        nn.init.zeros_(self.standing[-1].weight)
        nn.init.zeros_(self.standing[-1].bias)
        self.normal_head=nn.Sequential(nn.Linear(186,64),nn.ELU(),nn.Linear(64,6))
        nn.init.zeros_(self.normal_head[-1].weight)
        nn.init.zeros_(self.normal_head[-1].bias)
        self.register_buffer('normal_head_enabled',torch.tensor(False))
        self.jump_head=nn.Sequential(nn.Linear(186,64),nn.ELU(),nn.Linear(64,6))
        nn.init.zeros_(self.jump_head[-1].weight)
        nn.init.zeros_(self.jump_head[-1].bias)
        self.register_buffer('jump_head_enabled',torch.tensor(False))
        self.stairs_head=nn.Sequential(nn.Linear(186,64),nn.ELU(),nn.Linear(64,6))
        nn.init.zeros_(self.stairs_head[-1].weight)
        nn.init.zeros_(self.stairs_head[-1].bias)
        self.register_buffer('stairs_head_enabled',torch.tensor(False))
        self.register_buffer('residual_limit',torch.tensor([2.,2.,1.,2.,2.,1.]))
        self.register_buffer('target_mode',torch.tensor(False))
        self.register_buffer('residual_enabled',torch.tensor(1.))
        self.register_buffer('exact_target',torch.tensor(False))
        self.register_buffer('target_limit',torch.tensor([2.,2.,1.,2.,2.,1.]))
        self.register_buffer('stair_controller',torch.tensor(False))
        self.register_buffer('stair_velocity_gain',torch.tensor(1.3))
        self.register_buffer('stair_delta_limit',torch.tensor([4.,4.,1.,4.,4.,1.]))
        self.register_buffer('jump_landing_min_height',torch.tensor(1e6))
        self.register_buffer('jump_landing_wheel_min_height',torch.tensor(1e6))

    def forward(self, raw):
        original=self.base(self.normalizer(raw))
        physical=((raw[...,:175]-self.normalizer.prefix.mean)*self.normalizer.skill_scale).clamp(-10.,10.)
        features=torch.cat((physical,raw[...,175:],original),-1)
        # NORMAL/JUMP/STAIRS and recovery phases 0/1/2 remain exactly unchanged.
        enabled=raw[...,176]*raw[...,182]*raw[...,185]
        ramp=raw[...,183].clamp(0.,1.)
        prediction=self.standing(features)
        if bool(self.target_mode):
            if bool(self.exact_target):
                target=prediction.clamp(-self.target_limit,self.target_limit)
                residual=target-original
            else:residual=(prediction-original).clamp(-self.residual_limit,self.residual_limit)
        else:residual=prediction.tanh()*self.residual_limit
        output=original+(self.residual_enabled*enabled*ramp)[...,None]*residual
        if bool(self.stair_controller):
            normalized=self.normalizer(raw)
            reference_input=normalized.clone();reference_input[...,178]=0.
            reference=self.base(reference_input)
            delta=((original-reference)/self.stair_delta_limit).tanh()*self.stair_delta_limit
            stair_target=prediction.clone()
            feed=(self.stair_velocity_gain-1.)*raw[...,146]/(.04*12.5663706143592)
            stair_target[...,2]+=feed;stair_target[...,5]-=feed
            stair_target=(stair_target+delta).clamp(-self.stair_delta_limit,self.stair_delta_limit)
            output=output+raw[...,178:179]*(stair_target-original)
        landing=(raw[...,177:178]>.5)&(raw[...,182:183]>.5)&(raw[...,184:185]>=self.jump_landing_min_height-1e-5)
        output=torch.where(landing,prediction.clamp(-self.target_limit,self.target_limit),output)
        wheel_gate=(raw[...,177]>.5)&(raw[...,182]>.5)&(raw[...,184]>=self.jump_landing_wheel_min_height-1e-5)
        output=output.clone()
        output[...,2]=torch.where(wheel_gate,prediction[...,2].clamp(-320/120,320/120),output[...,2])
        output[...,5]=torch.where(wheel_gate,prediction[...,5].clamp(-320/120,320/120),output[...,5])
        if bool(self.normal_head_enabled):
            # Clean unclipped normalization for full-range NORMAL 3-DOF (vx +-0.4m/s, wz +-2.0rad/s, h 13.5..19.5cm)
            ns=self.normalizer.skill_scale.clone()
            ns[6::35]=2.5; ns[7::35]=0.5
            nphys=((raw[...,:175]-self.normalizer.prefix.mean)*ns).clamp(-10.,10.)
            norm_feat=torch.cat((nphys,raw[...,175:]),-1)
            norm_out=self.normal_head(norm_feat)
            output=torch.where(raw[...,175:176]>.5,norm_out,output)
        if bool(self.jump_head_enabled):
            ns=self.normalizer.skill_scale.clone()
            ns[6::35]=2.5; ns[7::35]=0.5
            jphys=((raw[...,:175]-self.normalizer.prefix.mean)*ns).clamp(-10.,10.)
            jump_out=self.jump_head(torch.cat((jphys,raw[...,175:]),-1))
            # Residual on top of working 14cm base jump -> iter 0 starts with 14cm working jump + 12,358 trainable params!
            output=torch.where(raw[...,177:178]>.5,output+jump_out,output)
        if bool(self.stairs_head_enabled):
            ns=self.normalizer.skill_scale.clone()
            ns[6::35]=2.5; ns[7::35]=0.5
            sphys=((raw[...,:175]-self.normalizer.prefix.mean)*ns).clamp(-10.,10.)
            stairs_out=self.stairs_head(torch.cat((sphys,raw[...,175:]),-1))
            output=torch.where(raw[...,178:179]>.5,stairs_out,output)
        return output

    @torch.jit.unused
    def __getitem__(self,index):
        return self.base[index]


class StandingRefinementActorCritic(FourModeActorCritic):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.actor=StandingResidualActor(self.actor,self.actor_obs_normalizer)
        self.actor_obs_normalizer=RawNormalizer()
        for parameter in self.actor.base.parameters():parameter.requires_grad_(False)

    def load_state_dict(self,state_dict,strict=True):
        migrated=not any(key.startswith('actor.base.') for key in state_dict)
        if 'actor.standing.0.weight' in state_dict and state_dict['actor.standing.0.weight'].shape[1]==186:
            state_dict=dict(state_dict)
            weight=state_dict['actor.standing.0.weight']
            state_dict['actor.standing.0.weight']=torch.cat((weight,weight.new_zeros(weight.shape[0],6)),-1)
            upgraded=True
        else:upgraded=False
        upgraded=upgraded or ('actor.base.jump_height_down' not in state_dict and not migrated)
        if not migrated:
            state_dict=dict(state_dict)
            for name in ('jump_heights','jump_height_down','jump_height_up','jump_height_gain','jump_prepare_min_height','jump_prepare_down','jump_prepare_up','jump_prepare_gain'):
                state_dict.setdefault('actor.base.'+name,getattr(self.actor.base,name).detach().clone())
            state_dict.setdefault('actor.target_mode',self.actor.target_mode.detach().clone())
            state_dict.setdefault('actor.residual_enabled',self.actor.residual_enabled.detach().clone())
            state_dict.setdefault('actor.exact_target',self.actor.exact_target.detach().clone())
            state_dict.setdefault('actor.target_limit',self.actor.target_limit.detach().clone())
            state_dict.setdefault('actor.stair_controller',self.actor.stair_controller.detach().clone())
            state_dict.setdefault('actor.stair_velocity_gain',self.actor.stair_velocity_gain.detach().clone())
            state_dict.setdefault('actor.stair_delta_limit',self.actor.stair_delta_limit.detach().clone())
            state_dict.setdefault('actor.jump_landing_min_height',self.actor.jump_landing_min_height.detach().clone())
            state_dict.setdefault('actor.jump_landing_wheel_min_height',self.actor.jump_landing_wheel_min_height.detach().clone())
            state_dict.setdefault('actor.normal_head_enabled',self.actor.normal_head_enabled.detach().clone())
            for k in ('actor.normal_head.0.weight','actor.normal_head.0.bias','actor.normal_head.2.weight','actor.normal_head.2.bias'):
                state_dict.setdefault(k,self.state_dict()[k].detach().clone())
            state_dict.setdefault('actor.jump_head_enabled',self.actor.jump_head_enabled.detach().clone())
            for k in ('actor.jump_head.0.weight','actor.jump_head.0.bias','actor.jump_head.2.weight','actor.jump_head.2.bias'):
                state_dict.setdefault(k,self.state_dict()[k].detach().clone())
            state_dict.setdefault('actor.stairs_head_enabled',self.actor.stairs_head_enabled.detach().clone())
            for k in ('actor.stairs_head.0.weight','actor.stairs_head.0.bias','actor.stairs_head.2.weight','actor.stairs_head.2.bias'):
                state_dict.setdefault(k,self.state_dict()[k].detach().clone())
        if migrated:
            translated=self.state_dict()
            for key,value in state_dict.items():
                if key.startswith('actor.'):
                    suffix=key[6:]
                    if suffix[0].isdigit():suffix='network.'+suffix
                    destination='actor.base.'+suffix
                elif key.startswith('actor_obs_normalizer.'):
                    destination='actor.normalizer.'+key[len('actor_obs_normalizer.'):]
                else:destination=key
                if destination not in translated:raise KeyError(destination)
                translated[destination]=value
            state_dict=translated
        nn.Module.load_state_dict(self,state_dict,strict=strict)
        return not (migrated or upgraded)


def register_standing_policy():
    import rsl_rl.runners.on_policy_runner as runner
    runner.StandingRefinementActorCritic=StandingRefinementActorCritic
