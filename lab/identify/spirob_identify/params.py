"""The fitted parameters and how each one edits the MuJoCo model.

Every parameter is searched in its own natural coordinate (log for scale factors) and
has a value that reproduces the source XML exactly, so the search starts at the XML.

Stage A (held poses): per-joint stiffness corrections and cable transmission (gain
and offset per cable).
Stage C (optional): cable stiffness kp. Shapes hardly constrain it; it needs tension.
Stage R (optional): routing moment-arm scale per cable. Degenerate with the cable gain.
Stage B (moves): damping law tau_i = d_i/k_i = tau0 * r_tau**(i-2).
Stage F (optional): one shared joint friction loss (hysteresis); not identifiable from
independent held poses.

Fixed: joint 1 (the clamp), absolute k2 (shapes under position control only fix
stiffness ratios; k2 stays at the XML prior until tension is measured), body
geometry and masses, joint limits.
"""
from dataclasses import dataclass
import numpy as np
import mujoco

LOG2 = float(np.log(2.))


@dataclass
class Spec:
    name: str
    stage: str
    x_xml: float          # value that reproduces the XML
    lo: float
    hi: float
    prior_sd: float | None
    unit: str
    meaning: str

    def physical(self, x):
        if self.name.startswith('log_k_'):
            return float(np.exp(x))
        if self.name.startswith('log10_'):
            return float(10 ** x)
        return float(x)


class ParamSet:
    def __init__(self, mjm, stages='A', smooth_sd=0.25, campaigns=None):
        """campaigns: give each campaign its own rest bend of the body. 8 Dec 2026: the robot rested
        bent +12.5 deg in one session and about -3 deg in the next, and that bend added to every pose
        on BOTH sides (both bent 6.2 deg per mm of pull): a set of the TPU body, not a cable offset
        (in the model the lengthened cable is slack, so an offset only shifts the pulled side)."""
        self.mjm = mjm
        self.campaigns = list(campaigns or [])
        self.njnt = mjm.njnt
        self.k_xml = mjm.jnt_stiffness.copy()
        self.d_xml = mjm.dof_damping.copy()
        self.f_xml = mjm.dof_frictionloss.copy()
        self.site_xml = mjm.site_pos.copy()
        self.gain_xml = mjm.actuator_gainprm.copy()
        self.bias_xml = mjm.actuator_biasprm.copy()
        self.smooth_sd = smooth_sd
        names = [mjm.site(i).name for i in range(mjm.nsite)]
        self.cable_sites = [np.array([i for i, n in enumerate(names) if n.startswith(f'c{c}_')]) for c in (0, 1)]
        if any(len(s) == 0 for s in self.cable_sites):
            raise ValueError('Expected tendon sites named c0_* and c1_*.')
        tau_xml = self.d_xml[1] / self.k_xml[1]
        ratios = (self.d_xml[2:] / self.k_xml[2:]) / (self.d_xml[1:-1] / self.k_xml[1:-1])
        r_tau_xml = float(np.median(ratios)) if len(ratios) else 1.
        kp = float(self.gain_xml[0, 0])
        specs = []
        for j in range(2, self.njnt):     # j_003 ... j_N (index 2...), k2 is the reference
            specs.append(Spec(f'log_k_{j + 1:03d}', 'A', 0., -2., 2., LOG2, 'factor on XML k',
                              f'stiffness of j_{j + 1:03d} relative to the XML prior'))
        for c in (0, 1):
            specs.append(Spec(f'gain_{c}', 'A', 1., .6, 1.2, None, '-',
                              f'cable {c}: share of measured displacement that reaches the body'))
        for c in (0, 1):
            specs.append(Spec(f'offset_{c}_mm', 'A', 0., -15., 15., None, 'mm',
                              f'cable {c}: rest-length error'))
        for name in self.campaigns:
            specs.append(Spec(f'rest_bend_deg@{name}', 'A', 0., -45., 45., None, 'deg',
                              f'rest bend of the body in campaign {name} (spring rest angles; the TPU takes a set)'))
        # A rest bend is spread over the joints in proportion to their compliance (as a pull would bend them).
        comp = 1. / self.k_xml[1:]
        self.bend_weights = comp / comp.sum()
        self.qpos_spring_xml = mjm.qpos_spring.copy()
        # Bend ~ cable travel / moment arm, so held shapes fix only gain/arm: the routing scale is
        # an optional stage R (fit it only with the gain fixed from an independent measurement).
        for c in (0, 1):
            specs.append(Spec(f'arm_{c}', 'R', 1., .8, 1.2, .05, '-',
                              f'cable {c}: scale on the lateral offset of its routing holes'))
        # Held shapes barely depend on kp (total bend 218.6 -> 221.8 deg for kp 2.5e3 -> 1e5 N/m at a
        # 25 mm pull), so it is not fitted from shapes (optional stage C). Above ~2e4 N/m the 2 ms
        # step is unstable; kv is scaled with sqrt(kp) to keep the cable's damping ratio.
        specs.append(Spec('log10_kp', 'C', float(np.log10(kp)), 3., 4.3, None, 'N/m',
                          'cable stiffness (position-actuator gain); needs tension data'))
        specs.append(Spec('log10_tau0', 'B', float(np.log10(tau_xml)), -3.5, 0., None, 's',
                          'damping time constant d/k at joint 2'))
        specs.append(Spec('r_tau', 'B', r_tau_xml, .7, 1.3, None, '-',
                          'ratio of damping time constant between neighbouring joints'))
        # Held poses each settle from straight, so friction acts as a dead band that mimics
        # stiffness: in the synthetic check (1 Dec 2026) it came out 10x too high and spoiled
        # the stiffness ratios (3.7 % -> 13 %). Optional stage F; needs a continuous replay.
        specs.append(Spec('friction_Nm', 'F', float(self.f_xml[1:].max()), 0., 5e-3, None,
                          'N m', 'shared joint friction loss (hysteresis)'))
        self.all_specs = specs
        self.set_stages(stages)

    def set_stages(self, stages, fixed=None):
        """Activate parameters of the given stages; others sit at ``fixed`` or the XML value."""
        self.stages = stages
        self.active = [s for s in self.all_specs if s.stage in stages]
        self.base = {s.name: s.x_xml for s in self.all_specs}
        if fixed:
            self.base.update(fixed)
        # The damping law replaces the XML damping once stage B is fitted or fixed from a fit.
        self.damping_law = bool(set(stages) & set('BF')) or any(
            s.stage in 'BF' and s.name in (fixed or {}) for s in self.all_specs)

    def set_active(self, names, fixed=None):
        """Activate exactly these parameters (by name); everything else at `fixed` or the XML."""
        self.set_stages(self.stages, fixed)
        by = {s.name: s for s in self.all_specs}
        self.active = [by[n] for n in names]

    # Vectors ---------------------------------------------------------------
    @property
    def names(self):
        return [s.name for s in self.active]

    def x0(self):
        return np.array([self.base[s.name] for s in self.active])

    def bounds(self):
        return np.array([s.lo for s in self.active]), np.array([s.hi for s in self.active])

    def full(self, X):
        """(C, n_active) -> dict name -> (C,) with inactive parameters at their base value."""
        X = np.atleast_2d(X)
        out = {n: np.full(len(X), v, float) for n, v in self.base.items()}
        for i, s in enumerate(self.active):
            out[s.name] = X[:, i]
        return out

    def as_dict(self, x):
        f = self.full(np.asarray(x)[None])
        return {k: float(v[0]) for k, v in f.items()}

    # Model fields ------------------------------------------------------------
    def fields(self, X):
        """Per-candidate MuJoCo model fields and cable transmission."""
        p = self.full(X)
        C = len(next(iter(p.values())))
        k = np.tile(self.k_xml, (C, 1))
        for j in range(2, self.njnt):
            k[:, j] = self.k_xml[j] * np.exp(p[f'log_k_{j + 1:03d}'])
        d = np.tile(self.d_xml, (C, 1))
        fr = np.tile(self.f_xml, (C, 1))
        if self.damping_law:
            tau0 = 10 ** p['log10_tau0']
            tau = tau0[:, None] * p['r_tau'][:, None] ** np.arange(self.njnt - 1)[None]
            d[:, 1:] = tau * k[:, 1:]
            fr[:, 1:] = p['friction_Nm'][:, None]
        site = np.tile(self.site_xml, (C, 1, 1))
        for c in (0, 1):
            site[:, self.cable_sites[c], 0] *= p[f'arm_{c}'][:, None]
        kp = 10 ** p['log10_kp']
        gain = np.tile(self.gain_xml, (C, 1, 1)); gain[:, :, 0] = kp[:, None]
        bias = np.tile(self.bias_xml, (C, 1, 1)); bias[:, :, 1] = -kp[:, None]
        bias[:, :, 2] = self.bias_xml[None, :, 2] * np.sqrt(kp[:, None] / self.gain_xml[None, :, 0])
        bends = {n: np.radians(p[f'rest_bend_deg@{n}']) for n in self.campaigns}
        return dict(jnt_stiffness=k, dof_damping=d, dof_frictionloss=fr, site_pos=site,
                    actuator_gainprm=gain, actuator_biasprm=bias), dict(
            gain=np.stack([p['gain_0'], p['gain_1']], 1), offset_mm=np.stack([p['offset_0_mm'], p['offset_1_mm']], 1),
            rest_bend_rad_by_campaign=bends)

    @staticmethod
    def offset_for(transmission, campaign, c):
        """Cable offsets [mm] of candidate c (shared by all campaigns)."""
        return transmission['offset_mm'][c]

    def spring_ref(self, transmission, campaign, c):
        """Spring rest angles (qpos_spring) of candidate c for a segment of `campaign`."""
        q = self.qpos_spring_xml.copy()
        bend = (transmission.get('rest_bend_rad_by_campaign') or {}).get(campaign)
        if bend is not None:
            q[1:] += bend[c] * self.bend_weights
        return q

    def apply_cpu(self, mjm, x):
        """Write one parameter vector into a CPU MjModel (for cross-checks and export)."""
        f, t = self.fields(np.asarray(x)[None])
        for name, value in f.items():
            getattr(mjm, name)[:] = value[0]
        return t['gain'][0], t['offset_mm'][0]

    # Prior ---------------------------------------------------------------
    def prior_residuals(self, x):
        """Rows r with 0.5·|r|² = penalty(x), for the least-squares polish."""
        x = np.asarray(x, float)
        out = [(x[i] - s.x_xml) / s.prior_sd for i, s in enumerate(self.active) if s.prior_sd]
        idx = [i for i, s in enumerate(self.active) if s.name.startswith('log_k_')]
        if len(idx) >= 2:
            out.extend(np.diff(np.r_[0., x[idx]], 2) / self.smooth_sd)
        return np.array(out, float)

    def penalty(self, X):
        """0.5 * sum of squared prior z-scores + smoothness of the stiffness corrections."""
        X = np.atleast_2d(X)
        pen = np.zeros(len(X))
        for i, s in enumerate(self.active):
            if s.prior_sd:
                pen += .5 * ((X[:, i] - s.x_xml) / s.prior_sd) ** 2
        idx = [i for i, s in enumerate(self.active) if s.name.startswith('log_k_')]
        if len(idx) >= 2:
            sk = np.concatenate([np.zeros((len(X), 1)), X[:, idx]], 1)   # k2 correction is 0
            curv = np.diff(sk, 2, axis=1)
            pen += .5 * np.sum((curv / self.smooth_sd) ** 2, 1)
        return pen


def load_model(xml, timestep=2e-3):
    """CPU model with the integrator MuJoCo-Warp supports (same as spirob-mjlab)."""
    mjm = mujoco.MjModel.from_xml_path(str(xml))
    mjm.opt.timestep = timestep
    mjm.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    return mjm
