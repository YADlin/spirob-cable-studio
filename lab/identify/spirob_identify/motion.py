"""Bounded motion plans derived from the MuJoCo model (no robot involved).

The braided line is practically inextensible (36 kg rated), so the cable is never the
weak part: the body is. Two things can damage it: driving a joint into its end stop
(the PLA wedges closing, ±30° in the model) and pulling the body into itself
(self-contact in a tight curl). With inextensible lines a third one is easy to cause:
the lengthened (antagonist) cable must be paid out by at least the length its path
actually takes, or the two cables pull against each other.

So, in simulation, one cable is shortened slowly (quasi-static, 0.5 mm steps) while the
other is fully slack, and at each step we record:

* the pulled cable's geometric shortening p (what an inextensible line commands),
* the antagonist's free path lengthening q(p) — "the length it takes",
* the largest joint angle as a fraction of its limit, self-contacts, pulling tension.

The safe travel P_safe is the first p where a joint reaches JOINT_FRACTION of its limit or
any self-contact appears, minus MARGIN_MM, taken as the minimum over stiffness profiles
(the true profile is not yet known) and both sides. Plans then command the pulled cable
to p and the antagonist to q(p) + ANTAGONIST_SLACK_MM, so it never takes load.
"""
import copy
import json
from pathlib import Path
import numpy as np
import mujoco

JOINT_FRACTION = .9
MARGIN_MM = 2.
ANTAGONIST_SLACK_MM = 3.
STEP_MM = .5
# Plausible stiffness profiles: the XML prior, a ±2 %/joint tilt (the 1 Dec 2026 joint fit's
# overall tilt was 2.4 %/joint), and, when given, a measured profile (k_i/k_2 per joint).
VARIANTS = {'xml prior': 1., 'tip softer (x0.98/joint)': .98, 'tip stiffer (x1.02/joint)': 1.02}


def _model(xml, ratio):
    m = mujoco.MjModel.from_xml_path(str(xml))
    m.opt.timestep = 2e-3
    m.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    if np.ndim(ratio):                               # measured profile: k_i / k_2 for j_002 … j_N
        w = np.asarray(ratio, float)
        m.jnt_stiffness[1:] = m.jnt_stiffness[1] * w / w[0]
    else:
        m.jnt_stiffness[1:] *= ratio ** np.arange(m.njnt - 1)
    return m


def measured_profile(joint_fit_json):
    """k_i/k_2 from a Lab joint fit (lab/joint_fit.py output)."""
    j = json.loads(Path(joint_fit_json).read_text())
    return [x['weight'] for x in j['joints']]


def sweep(xml, pulled, ratio=1., max_mm=80.):
    """Quasi-static pull of model cable `pulled` (0/1) with the other cable slack."""
    m = _model(xml, ratio)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    L0 = d.ten_length.copy()
    other = 1 - pulled
    rng = m.jnt_range[1:]
    rows = []
    ctrl = L0.copy(); ctrl[other] += .06
    for p in np.arange(0, max_mm + 1e-9, STEP_MM):
        target = ctrl.copy(); target[pulled] = L0[pulled] - p / 1000
        start = d.ctrl.copy() if p else L0.copy()
        for i in range(50):                                   # 0.1 s ramp
            d.ctrl[:] = start + (i + 1) / 50 * (target - start)
            mujoco.mj_step(m, d)
        for _ in range(200):                                  # 0.4 s settle
            mujoco.mj_step(m, d)
        q = d.qpos[1:]
        frac = float(np.max(np.where(q >= 0, q / rng[:, 1], q / rng[:, 0])))
        pairs = sorted({tuple(sorted((m.geom(c.geom1).name, m.geom(c.geom2).name))) for c in d.contact[:d.ncon]})
        rows.append(dict(p_cmd_mm=float(p), p_geom_mm=float((L0[pulled] - d.ten_length[pulled]) * 1000),
                         q_free_mm=float((d.ten_length[other] - L0[other]) * 1000),
                         joint_fraction=frac, bend_deg=float(np.degrees(q.sum())), contacts=len(pairs),
                         contact_pairs=pairs[:3], tension_N=float(-d.actuator_force[pulled]),
                         settled=bool(np.abs(d.qvel).max() < 1e-2)))
        if frac >= 1. or len(pairs) and frac > .5 or not np.isfinite(d.qpos).all():
            break
    return rows


def first_unsafe(rows):
    for r in rows:
        if r['joint_fraction'] >= JOINT_FRACTION or r['contacts']:
            return r
    return None


def derive(xml, max_mm=80., extra=None):
    """Safe pulled travel and the antagonist length curve, robust over stiffness profiles.

    extra: {name: profile} measured profiles added to VARIANTS."""
    variants = dict(VARIANTS, **(extra or {}))
    out = dict(rule=dict(joint_fraction=JOINT_FRACTION, margin_mm=MARGIN_MM, antagonist_slack_mm=ANTAGONIST_SLACK_MM,
                         step_mm=STEP_MM, variants={k: (v if not np.ndim(v) else 'measured profile') for k, v in variants.items()}),
               sweeps={})
    limits = []
    for side in (0, 1):
        for name, r in variants.items():
            rows = sweep(xml, side, r, max_mm)
            bad = first_unsafe(rows)
            lim = (bad['p_geom_mm'] if bad else rows[-1]['p_geom_mm'])
            out['sweeps'][f'cable {side} pulled, {name}'] = dict(rows=rows, first_unsafe=bad, limit_p_mm=lim)
            limits.append((lim, side, name, bad))
    lim, side, name, bad = min(limits, key=lambda t: t[0])
    p_safe = float(np.floor((lim - MARGIN_MM) / STEP_MM) * STEP_MM)
    # Antagonist free lengthening q(p): the largest over variants (most payout needed), per side.
    q_curves = {}
    for s in (0, 1):
        grid = np.arange(0, p_safe + 1e-9, STEP_MM)
        qs = []
        for nm in variants:
            rows = out['sweeps'][f'cable {s} pulled, {nm}']['rows']
            pg = np.array([r['p_geom_mm'] for r in rows]); qq = np.array([r['q_free_mm'] for r in rows])
            qs.append(np.interp(grid, pg, qq))
        q_curves[s] = dict(p_mm=grid.tolist(), q_mm=np.max(qs, axis=0).tolist())
    worst_excess = max(max(np.array(c['q_mm']) - np.array(c['p_mm'])) for c in q_curves.values())
    out.update(p_safe_mm=p_safe, limited_by=dict(side=side, variant=name, at=bad), antagonist=q_curves,
               symmetric_payout_check=dict(
                   max_q_minus_p_mm=float(worst_excess),
                   meaning='q - p > 0 means the Lab\'s symmetric Difference mode (each cable D/2) would leave the '
                           'antagonist shorter than its path: two inextensible lines pulling against each other.'))
    return out


def q_of(bounds, side, p):
    c = bounds['antagonist'][str(side)] if str(side) in bounds['antagonist'] else bounds['antagonist'][side]
    return float(np.interp(p, c['p_mm'], c['q_mm']))


def model_pose(bounds, side, p):
    """Model-cable displacement [mm] for pulling cable `side` by p (antagonist follows + slack)."""
    d = np.zeros(2)
    d[side] = -p
    d[1 - side] = q_of(bounds, side, p) + ANTAGONIST_SLACK_MM if p > 0 else 0.
    return d


def to_lab_lengths(d_model, rest, mapping, signs):
    """Drive-axis lengths [mm] for a model displacement (inverse of the Lab's mapping)."""
    L = np.array(rest, float).copy()
    for k in range(2):
        L[mapping[k]] = rest[mapping[k]] + d_model[k] / signs[k]
    return L


# Same rule as the motor owner (spirob_cable.model.move_speed): the RMCS-2303 overspeeds short fast
# moves (8 Dec 2026: 12.5 mm at 20 mm/s ran at 40 mm/s), so above FREE_SPEED a move must last
# MIN_FAST_MOVE_S. Planning with it keeps the planned speeds equal to what the motor will do.
FREE_SPEED_MM_S = 5.
MIN_FAST_MOVE_S = 1.


def lead_speed(speed, distance):
    if speed <= FREE_SPEED_MM_S:
        return float(speed)
    return float(min(speed, max(FREE_SPEED_MM_S, distance / MIN_FAST_MOVE_S)))


def row(L, prev, speed, label):
    """A Lab 'Both cables' row; per-cable speeds scaled so both cables arrive together."""
    delta = np.abs(np.asarray(L) - np.asarray(prev))
    lead = lead_speed(speed, float(delta.max()))
    if lead < speed:
        label = label.replace(f'at {speed:g} mm/s', f'at {lead:.1f} mm/s')
    v = lead * delta / max(delta.max(), 1e-9)
    s = [float(max(.05, round(x, 3))) for x in v]
    return dict(mode='Both cables', x=round(float(L[0]), 3), y=round(float(L[1]), 3), s1=s[0], s2=s[1], steps=1, label=label)


def plans(bounds, rest, mapping, signs, seed=7, steps=8, slow=5., fast=20.):
    P = bounds['p_safe_mm']
    lab = lambda d: to_lab_lengths(d, rest, mapping, signs)
    zero = lab(np.zeros(2))

    def build(seq):
        rows, prev = [row(zero, zero, slow, 'Initial rest reference')], zero
        for d, speed, label in seq:
            L = lab(d)
            rows.append(row(L, prev, speed, label)); prev = L
        return rows

    # C1a: shared D sweep (one cable pulled, the other following its free length), slow, both ways,
    # rest references, then fast steps whose moves are recorded for damping.
    seq = []
    for side in (0, 1):
        for k in list(range(1, steps + 1)) + list(range(steps - 1, -1, -1)):
            p = P * k / steps
            seq.append((model_pose(bounds, side, p), slow, f'Shared sweep, cable {side} pulled {p:.1f} mm'))
        seq.append((np.zeros(2), slow, 'Rest reference'))
    for side in (0, 1):
        for frac in (.5, .9):
            seq.append((model_pose(bounds, side, frac * P), fast, f'Fast step: cable {side} to {frac * P:.1f} mm at {fast:g} mm/s'))
            seq.append((np.zeros(2), fast, f'Fast step back to rest at {fast:g} mm/s'))
    shared = build(seq)
    # C1b: single cable varied; the other is first paid out to the most it will need, then held.
    seq = []
    for side in (0, 1):
        hold = q_of(bounds, side, P) + ANTAGONIST_SLACK_MM
        d_hold = np.zeros(2); d_hold[1 - side] = hold
        seq.append((d_hold.copy(), slow, f'Pay out cable {1 - side} to +{hold:.1f} mm (body stays straight)'))
        for k in list(range(1, steps + 1)) + list(range(steps - 1, -1, -1)):
            d = d_hold.copy(); d[side] = -P * k / steps
            seq.append((d, slow, f'Single cable {side}: {P * k / steps:.1f} mm, cable {1 - side} held'))
        seq.append((np.zeros(2), slow, f'Cable {1 - side} back to rest'))
    single = build(seq)
    # C2: validation, seeded and different from C1 (random amplitudes, sides and speeds).
    rng = np.random.default_rng(seed)
    seq = []
    for i in range(15):
        side = int(rng.integers(2)); p = float(np.round(rng.uniform(.15, .95) * P, 1))
        seq.append((model_pose(bounds, side, p), float(rng.choice([3., 5., 8.])), f'Validation pose {i + 1}: cable {side} {p:.1f} mm'))
    for side, frac, speed in ((0, .7, 10.), (1, .4, 20.), (1, .8, 10.), (0, .3, 20.)):
        seq.append((model_pose(bounds, side, frac * P), speed, f'Validation step: cable {side} to {frac * P:.1f} mm at {speed:g} mm/s'))
        seq.append((np.zeros(2), speed, 'Validation step back to rest'))
    validation = build(seq)
    return dict(shared_D=shared, single_cable=single, validation=validation)


def write_plan(path, rows, dwell_s=2., return_speed=2.):
    """The Lab's plan file (Campaign window → Load plan)."""
    Path(path).write_text(json.dumps(dict(rows=rows, dwell_s=dwell_s, return_speed_mm_s=return_speed), indent=2) + '\n')


def plot(bounds, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(14, 4), layout='constrained')
    for name, s in bounds['sweeps'].items():
        rows = s['rows']; p = [r['p_geom_mm'] for r in rows]
        ls = '-' if 'cable 0' in name else '--'
        ax[0].plot(p, [r['joint_fraction'] for r in rows], ls, label=name)
        ax[1].plot(p, [r['q_free_mm'] for r in rows], ls)
        ax[2].plot(p, [r['tension_N'] for r in rows], ls)
    P = bounds['p_safe_mm']
    for a in ax:
        a.axvline(P, color='k', lw=1); a.grid(alpha=.3); a.set_xlabel('pulled cable shortening p [mm]')
    ax[0].axhline(JOINT_FRACTION, color='r', lw=1)
    ax[0].set_ylabel('largest joint angle / its limit'); ax[0].legend(fontsize=7)
    ax[1].plot([0, P], [0, P], 'k:', lw=1, label='symmetric payout q = p'); ax[1].legend(fontsize=7)
    ax[1].set_ylabel('antagonist free lengthening q [mm]')
    ax[2].set_ylabel('pulling tension [N] (XML stiffness)')
    fig.suptitle(f'Safe pulled travel P_safe = {P:.1f} mm (black line)')
    fig.savefig(path, dpi=130); plt.close(fig)
