"""One-sided jump attitude costs; negative pitch is backward lean."""
import torch


def backward_pitch_terms(pitch, pitch_rate):
    backward_angle = (-pitch).clamp_min(0.)
    # Forward rotation while leaning backward is recovery, not deterioration.
    backward_rate = torch.where(pitch < 0., (-pitch_rate).clamp_min(0.), 0.)
    return backward_angle, backward_rate
