"""The identification loss (agreed with NYK on 1 Dec 2026).

    J(θ) = w_s · mean_static ρ(‖e‖/σ) + w_d · mean_dynamic ρ(‖e‖/σ) + (prior(θ) + smooth(θ)) / N

* e: simulated minus measured landmark position in the bending plane [mm].
* σ: landmark noise [mm] from repeated held poses (data.estimate_sigma).
* ρ: Huber, quadratic up to c = 3 (in σ units), linear beyond, so one misdetected
  point cannot dominate.
* Each term is a mean over its own points, so many video frames cannot outweigh the
  held poses; w_s = w_d = 0.5 when both exist, otherwise the one present gets 1.
* Prior and smoothness are divided by N (all observed points), which makes J the
  per-point negative log posterior: priors matter only where the data are silent.
* A world that failed (NaN, still moving at the end of a held pose) scores ρ(10 c)
  on every point of that segment.
"""
import numpy as np
from .sim import BatchSim, control, landmarks_for, neutral_lengths, settle_schedule

HUBER_C = 3.
SETTLED_QVEL = 1e-2       # rad/s; a held pose still moving faster than this is a failure


def huber(z, c=HUBER_C):
    z = np.abs(z)
    return np.where(z <= c, .5 * z * z, c * (z - .5 * c))


def _copy(mjm):
    """Independent CPU copy of a compiled model (site positions are changed on it)."""
    import copy
    return copy.deepcopy(mjm)


class Evaluator:
    """Scores many candidate parameter vectors on a fixed list of segments, on the GPU."""

    def __init__(self, mjm, params, segments, sigma, n_candidates, settle_s=2.0, antagonist='slack',
                 weights=(.5, .5), frame_dt=.004):
        # frame_dt is the simulation record interval, not the camera rate: predictions are
        # interpolated to the camera times, and a 33 ms record interval costs ~0.6 mm in fast moves.
        self.params, self.segments, self.sigma = params, segments, float(sigma)
        self.C, self.S = n_candidates, len(segments)
        self.antagonist = antagonist
        replay = max([s.t_in[-1] for s in segments if s.kind == 'transient'] +
                     [s.t_obs[np.isfinite(s.t_obs)].max(initial=0.) for s in segments] + [0.])
        self.sim = BatchSim(mjm, self.C * self.S, settle_s=settle_s, replay_s=replay, frame_dt=frame_dt)
        self._mjm_cpu = _copy(mjm)
        self._neutral = {}
        has_s = any(s.kind == 'static' for s in segments)
        has_d = any(s.kind == 'transient' for s in segments)
        ws, wd = weights
        self.ws, self.wd = (ws / (ws + wd), wd / (ws + wd)) if has_s and has_d else (float(has_s), float(has_d))
        self.n_static = sum(s.n_points for s in segments if s.kind == 'static')
        self.n_dynamic = sum(s.n_points for s in segments if s.kind == 'transient')
        self.n_points = self.n_static + self.n_dynamic
        self.evaluations = 0

    def schedule(self, transmission, site_pos):
        """(nsteps, C*S, nu) cable lengths for every (candidate, segment) world."""
        sim = self.sim
        out = np.empty((sim.nsteps, self.C * self.S, sim.mjm.nu), np.float32)
        t_replay = (np.arange(sim.nsteps) - sim.settle_steps + 1) * sim.dt
        for c in range(self.C):
            g = transmission['gain'][c]
            key = site_pos[c].tobytes()
            if key not in self._neutral:
                if len(self._neutral) > 4096:
                    self._neutral.clear()
                self._neutral[key] = neutral_lengths(self._mjm_cpu, site_pos[c])
            L0 = self._neutral[key]
            for s, seg in enumerate(self.segments):
                w = c * self.S + s
                o = self.params.offset_for(transmission, seg.campaign, c)
                if seg.kind == 'static':
                    ctrl = control(L0, seg.disp_mm[0], g, o, self.antagonist)
                    out[:, w] = ctrl
                else:
                    disp = np.stack([np.interp(np.clip(t_replay, 0, None), seg.t_in, seg.disp_mm[:, u])
                                     for u in range(2)], -1)
                    ctrl = control(L0, disp, g, o, self.antagonist)
                    out[:, w] = ctrl
                    ctrl = ctrl[sim.settle_steps - 1]
                out[:sim.settle_steps, w] = settle_schedule(L0, ctrl, sim.settle_steps, sim.dt)
        return out

    def simulate(self, X):
        X = np.atleast_2d(X)
        n = len(X)
        if n > self.C:
            raise ValueError(f'At most {self.C} candidates per batch.')
        Xp = np.vstack([X, np.repeat(X[-1:], self.C - n, 0)])          # pad the batch
        fields, transmission = self.params.fields(Xp)
        world = {k: np.repeat(v, self.S, axis=0) for k, v in fields.items()}
        world['qpos_spring'] = np.stack([self.params.spring_ref(transmission, seg.campaign, c)
                                         for c in range(self.C) for seg in self.segments])
        out = self.sim.run(world, self.schedule(transmission, fields['site_pos']))
        self.evaluations += n
        return out, n

    def predictions(self, X):
        """Per candidate and segment: predicted landmarks at the observation times [mm]."""
        out, n = self.simulate(X)
        J = out['joints_mm']                                  # (nrec, C*S, njnt, 2)
        preds = []
        for c in range(n):
            row = []
            for s, seg in enumerate(self.segments):
                w = c * self.S + s
                lm = landmarks_for(J[:, w], seg.mode)          # (nrec, L, 2)
                if seg.kind == 'static':
                    p = lm[-1][None]
                    ok = bool(np.isfinite(p).all() and out['qvel_max'][w] < SETTLED_QVEL and not out['overflow'][w])
                else:
                    p = np.stack([np.stack([np.interp(seg.t_obs, out['t'], lm[:, i, a]) for a in range(2)], -1)
                                  for i in range(lm.shape[1])], 1)
                    ok = bool(np.isfinite(p).all() and not out['overflow'][w])
                row.append(dict(points=p, ok=ok, force=out['force'][w], qvel_max=float(out['qvel_max'][w])))
            preds.append(row)
        return preds, out['contacts']

    def residual_terms(self, pred_row):
        """Static and dynamic mean Huber loss and per-segment RMSE [mm] for one candidate."""
        sums = dict(static=0., transient=0.)
        rmse = []
        for seg, p in zip(self.segments, pred_row):
            m = seg.mask
            if p['ok']:
                e = np.linalg.norm(p['points'] - seg.obs_mm, axis=-1)[m]
                sums[seg.kind] += float(huber(e / self.sigma).sum())
                rmse.append(float(np.sqrt(np.mean(e ** 2))))
            else:
                sums[seg.kind] += float(huber(np.full(m.sum(), 10 * HUBER_C)).sum())
                rmse.append(float('nan'))
        static = sums['static'] / max(self.n_static, 1)
        dynamic = sums['transient'] / max(self.n_dynamic, 1)
        return static, dynamic, rmse

    def __call__(self, X):
        """Loss for each row of X (physical units of the active parameters)."""
        X = np.atleast_2d(X)
        values = []
        for start in range(0, len(X), self.C):
            chunk = X[start:start + self.C]
            preds, _ = self.predictions(chunk)
            pen = self.params.penalty(chunk)
            for row, pn in zip(preds, pen):
                st, dy, _ = self.residual_terms(row)
                values.append(self.ws * st + self.wd * dy + pn / max(self.n_points, 1))
        return np.array(values)

    def residuals(self, X):
        """Whitened residual vectors r (one row per candidate) with 0.5·|r|² / N = J.

        Data rows are e/σ per axis, scaled by the term weight and by the Huber IRLS weight
        min(1, c/z) at the current point (equal to ρ in the quadratic range); then the prior
        and smoothness rows. Used by the least-squares polish.
        """
        X = np.atleast_2d(X)
        rows = []
        N = max(self.n_points, 1)
        scale = {'static': np.sqrt(self.ws * N / max(self.n_static, 1)),
                 'transient': np.sqrt(self.wd * N / max(self.n_dynamic, 1))}
        for start in range(0, len(X), self.C):
            chunk = X[start:start + self.C]
            preds, _ = self.predictions(chunk)
            for x, row in zip(chunk, preds):
                parts = []
                for seg, p in zip(self.segments, row):
                    m = seg.mask[..., None] & np.ones(2, bool)
                    if p['ok']:
                        e = (p['points'] - seg.obs_mm) / self.sigma
                        z = np.linalg.norm(e, axis=-1, keepdims=True)
                        w = np.sqrt(np.minimum(1., HUBER_C / np.maximum(z, 1e-12)))
                        r = np.where(m, e * w, 0.)
                    else:
                        r = np.where(m, 10 * HUBER_C / np.sqrt(2), 0.)
                    parts.append(scale[seg.kind] * r.ravel())
                parts.append(self.params.prior_residuals(x))
                rows.append(np.concatenate(parts))
        return np.array(rows)

    def score(self, x):
        """Detailed result for one parameter vector: loss parts and per-segment errors."""
        preds, contacts = self.predictions(np.asarray(x)[None])
        st, dy, rmse = self.residual_terms(preds[0])
        pen = float(self.params.penalty(np.asarray(x)[None])[0])
        per = []
        for seg, p, r in zip(self.segments, preds[0], rmse):
            e = np.linalg.norm(p['points'] - seg.obs_mm, axis=-1)
            tip = e[..., -1][seg.mask[..., -1]] if seg.mode == 'joints' else np.array([])
            per.append(dict(campaign=seg.campaign, number=seg.number, label=seg.label, kind=seg.kind,
                            role=seg.role, rmse_mm=r, ok=p['ok'],
                            max_mm=float(np.nanmax(np.where(seg.mask, e, np.nan))) if p['ok'] else None,
                            tip_mm=float(np.sqrt(np.mean(tip ** 2))) if p['ok'] and tip.size else None,
                            tension_N=(-np.asarray(p['force'])).tolist(),
                            disp_mm=seg.disp_mm[-1].tolist(),
                            predicted_mm=p['points'].tolist() if seg.kind == 'static' else None))
        valid = [r['rmse_mm'] for r in per if r['ok']]
        pts = np.concatenate([np.linalg.norm(p['points'] - seg.obs_mm, axis=-1)[seg.mask]
                              for seg, p in zip(self.segments, preds[0]) if p['ok']] or [np.array([])])
        return dict(loss=self.ws * st + self.wd * dy + pen / max(self.n_points, 1), static=st, dynamic=dy,
                    penalty=pen, rmse_mm=float(np.sqrt(np.mean(pts ** 2))) if pts.size else None,
                    median_pose_rmse_mm=float(np.median(valid)) if valid else None,
                    failed=sum(not r['ok'] for r in per), contacts=contacts, segments=per)
