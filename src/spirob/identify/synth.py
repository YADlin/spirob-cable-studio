"""Synthetic campaigns for checking the pipeline before any camera-based fit.

A known parameter vector ("truth") generates landmark data for the planned first
campaign design, noise is added, and the fit must recover the truth and predict a
separately designed validation campaign. This shows which parameters the planned
campaigns can identify, without using the robot or the uncalibrated camera.

Displacements are in model cable order; negative = cable shortened (pulled).
"""
import numpy as np
from .data import Campaign, Segment, landmark_names
from .loss import Evaluator


def design_c1(transients=True):
    """The proposed fit campaign C1 (see the Notion plan)."""
    poses = []
    D = list(range(-60, 61, 10))
    for i, d in enumerate(D + D[-2::-1]):                         # forward then reverse
        poses.append(('Difference sweep', [d / 2, -d / 2], 'measurement'))
        if i % 10 == 9:
            poses.append(('Reference D=0', [0., 0.], 'reference'))
    for c in (0, 1):
        for a in (-10, -20, -30):
            v = [0., 0.]; v[c] = a
            poses.append((f'Cable {c} only', v, 'measurement'))
        poses.append(('Reference D=0', [0., 0.], 'reference'))
    moves = []
    if transients:
        for rep in range(3):
            for a, b in ((0, 30), (30, 0), (0, -30), (-30, 0)):
                moves.append((f'Step D {a:+d}->{b:+d} #{rep + 1}', a, b, 20.))
    return poses, moves


def design_c2(seed=7, n=15, transients=True):
    """Validation campaign C2: seeded random poses and steps not used in C1."""
    rng = np.random.default_rng(seed)
    poses = []
    for i in range(n):
        kind = rng.choice(['difference', 'single', 'independent'])
        if kind == 'difference':
            d = rng.uniform(-50, 50); v = [d / 2, -d / 2]
        elif kind == 'single':
            v = [0., 0.]; v[int(rng.integers(2))] = -rng.uniform(5, 30)
        else:
            v = list(rng.uniform(-30, 10, 2))
        poses.append((f'Random {kind}', [float(x) for x in v], 'measurement'))
    moves = []
    if transients:
        for a, b, speed in ((0, 20, 10.), (20, -20, 20.), (-20, 0, 10.), (0, 45, 20.)):
            moves.append((f'Step D {a:+d}->{b:+d} at {speed:g} mm/s', a, b, speed))
    return poses, moves


def ramp(a, b, speed, pre=.3, post=2.5, dt=.2):
    """Measured-like D step: per-cable speed `speed`, sampled every `dt` s (encoder rate)."""
    move = abs(b - a) / 2 / speed
    t = np.arange(0, pre + move + post + 1e-9, dt)
    D = np.interp(t, [0, pre, pre + move, t[-1]], [a, a, b, b])
    return t, np.stack([D / 2, -D / 2], 1)


def segments_from_design(name, design, njnt, mode='centres', fps=30.):
    poses, moves = design
    names = landmark_names(njnt, mode)
    segs = []
    for i, (label, v, role) in enumerate(poses):
        segs.append(Segment(name, i + 1, label, 'static', mode, np.zeros(1), np.array([v], float),
                            np.array([np.inf]), np.zeros((1, len(names), 2)), np.ones((1, len(names)), bool), role))
    for j, (label, a, b, speed) in enumerate(moves):
        t, disp = ramp(a, b, speed)
        t_obs = np.arange(0, t[-1], 1 / fps)
        segs.append(Segment(name, len(poses) + j + 1, label, 'transient', mode, t, disp, t_obs,
                            np.zeros((len(t_obs), len(names), 2)), np.ones((len(t_obs), len(names)), bool)))
    return segs


def make_truth(params, seed=3, stages='A'):
    """A plausible 'true' robot: a smooth stiffness deviation and realistic cable errors."""
    rng = np.random.default_rng(seed)
    x = params.as_dict(params.x0())
    ks = [n for n in x if n.startswith('log_k_')]
    u = np.linspace(0, 1, len(ks))
    profile = .35 * np.sin(np.pi * u * rng.uniform(.8, 1.6) + rng.uniform(0, 1)) + .25 * u
    for n, v in zip(ks, profile):
        x[n] = float(v)
    x.update(gain_0=.9, gain_1=.93, offset_0_mm=1.5, offset_1_mm=-1., arm_0=1.03, arm_1=.98)
    if 'B' in stages:
        x.update(log10_tau0=float(np.log10(.12)), r_tau=1.04)
    if 'F' in stages:
        x.update(friction_Nm=2e-4)
    return x


def synthesize(mjm, params, truth, segments, noise_mm, seed=11, settle_s=2.0, antagonist='slack', engine='gpu',
               xml=None):
    """Fill the segments' observations from the truth, plus Gaussian noise per axis."""
    rng = np.random.default_rng(seed)
    xt = np.array([truth[n] for n in params.names])
    if engine == 'cpu':
        from .cpu import CpuEvaluator
        ev = CpuEvaluator(mjm, params, segments, noise_mm, 1, settle_s=settle_s, antagonist=antagonist, xml=xml)
    else:
        ev = Evaluator(mjm, params, segments, sigma=noise_mm, n_candidates=1, settle_s=settle_s, antagonist=antagonist)
    preds, _ = ev.predictions(xt[None])
    if hasattr(ev, 'close'):
        ev.close()
    for seg, p in zip(segments, preds[0]):
        if not p['ok']:
            raise RuntimeError(f'Truth failed to settle on segment {seg.label}.')
        seg.obs_mm = p['points'] + rng.normal(0, noise_mm, p['points'].shape)
    return segments


def synthetic_campaign(name, segments, warnings=None):
    return Campaign(name, None, segments, None, warnings or ['Synthetic data generated from a known parameter vector.'],
                    dict(synthetic=True))
