"""CPU engine: the same predictions as the GPU Evaluator, from plain MuJoCo in worker processes.

Used when no CUDA device is visible (8 Dec 2026: the PC booted a kernel whose NVIDIA module
did not match the installed libraries). Each (candidate, segment) pair is one task: the
candidate's model fields are written into a CPU MjModel, the cables ramp to the segment's
start, settle, then replay the measured cable lengths; landmarks are recorded every 4 ms
during the replay, exactly as BatchSim does. Same integrator (implicitfast) and timestep.
"""
import multiprocessing as mp
import os
import numpy as np
from .loss import Evaluator, SETTLED_QVEL
from .sim import Plane, control, landmarks_for, neutral_lengths, settle_schedule

_W = {}


def _init(xml, timestep):
    import mujoco
    from .params import load_model
    m = load_model(xml, timestep)
    _W.update(m=m, d=mujoco.MjData(m), plane=Plane(m), neutral={}, mujoco=mujoco)


def _run(task):
    """One world: fields, cable schedule (settle + replay) -> recorded joints."""
    mj, m, d, plane = _W['mujoco'], _W['m'], _W['d'], _W['plane']
    fields, kind, sched_args, settle_steps, replay_steps, stride = task
    for name, value in fields.items():
        getattr(m, name)[:] = value
    key = fields['site_pos'].tobytes()
    if key not in _W['neutral']:
        if len(_W['neutral']) > 2048:
            _W['neutral'].clear()
        _W['neutral'][key] = neutral_lengths(m, fields['site_pos'])
    L0 = _W['neutral'][key]
    gain, offset, antagonist, disp_start, t_in, disp = sched_args
    dt = m.opt.timestep
    if kind == 'static':
        start = control(L0, disp_start, gain, offset, antagonist)
        replay = None
    else:
        t_rep = (np.arange(replay_steps) + 1) * dt
        d_all = np.stack([np.interp(np.r_[0., t_rep], t_in, disp[:, u]) for u in range(2)], -1)
        ctrl = control(L0, d_all, gain, offset, antagonist)
        start, replay = ctrl[0], ctrl[1:]
    mj.mj_resetData(m, d)
    for row in settle_schedule(L0, start, settle_steps, dt):
        d.ctrl[:] = row
        mj.mj_step(m, d)
    rec_t, rec = [0.], [_joints(d, plane)]
    if replay is not None:
        for i, row in enumerate(replay):
            d.ctrl[:] = row
            mj.mj_step(m, d)
            if (i + 1) % stride == 0 or i == len(replay) - 1:
                rec_t.append((i + 1) * dt); rec.append(_joints(d, plane))
    return np.array(rec_t), np.array(rec), float(np.abs(d.qvel).max()), (-d.actuator_force).copy(), int(d.ncon)


def _joints(d, plane):
    return plane.project_mm(np.vstack([d.xanchor[1:], d.site_xpos[plane.tip]]))


class CpuEvaluator(Evaluator):
    """Evaluator with the same interface, computed by a pool of CPU worker processes."""

    def __init__(self, mjm, params, segments, sigma, n_candidates, settle_s=2.0, antagonist='slack',
                 weights=(.5, .5), frame_dt=.004, xml=None, timestep=None, workers=None):
        self.params, self.segments, self.sigma = params, segments, float(sigma)
        self.C, self.S = n_candidates, len(segments)
        self.antagonist = antagonist
        dt = float(mjm.opt.timestep if timestep is None else timestep)
        self.dt = dt
        self.settle_steps = int(round(settle_s / dt))
        self.stride = max(1, int(round(frame_dt / dt)))
        has_s = any(s.kind == 'static' for s in segments)
        has_d = any(s.kind == 'transient' for s in segments)
        ws, wd = weights
        self.ws, self.wd = (ws / (ws + wd), wd / (ws + wd)) if has_s and has_d else (float(has_s), float(has_d))
        self.n_static = sum(s.n_points for s in segments if s.kind == 'static')
        self.n_dynamic = sum(s.n_points for s in segments if s.kind == 'transient')
        self.n_points = self.n_static + self.n_dynamic
        self.evaluations = 0
        workers = workers or max(1, (os.cpu_count() or 2) - 2)
        self.pool = mp.get_context('spawn').Pool(workers, initializer=_init, initargs=(str(xml), dt))

    def close(self):
        self.pool.close(); self.pool.join()

    def predictions(self, X):
        X = np.atleast_2d(X)
        n = len(X)
        fields, transmission = self.params.fields(X)
        tasks = []
        for c in range(n):
            f = {k: np.ascontiguousarray(v[c]) for k, v in fields.items()}
            g = transmission['gain'][c]
            for seg in self.segments:
                o = self.params.offset_for(transmission, seg.campaign, c)
                f = dict(f, qpos_spring=self.params.spring_ref(transmission, seg.campaign, c))
                if seg.kind == 'static':
                    tasks.append((f, 'static', (g, o, self.antagonist, seg.disp_mm[0], None, None),
                                  self.settle_steps, 0, self.stride))
                else:
                    replay = int(np.ceil(max(seg.t_in[-1], np.max(seg.t_obs)) / self.dt))
                    tasks.append((f, 'transient', (g, o, self.antagonist, None, seg.t_in, seg.disp_mm),
                                  self.settle_steps, replay, self.stride))
        out = self.pool.map(_run, tasks, chunksize=max(1, len(tasks) // (4 * self.pool._processes)))
        self.evaluations += n
        preds, k, contacts = [], 0, 0
        for c in range(n):
            row = []
            for seg in self.segments:
                t, J, qv, force, ncon = out[k]; k += 1
                contacts += ncon
                lm = landmarks_for(J, seg.mode)
                if seg.kind == 'static':
                    p = lm[-1][None]
                    ok = bool(np.isfinite(p).all() and qv < SETTLED_QVEL)
                else:
                    p = np.stack([np.stack([np.interp(seg.t_obs, t, lm[:, i, a]) for a in range(2)], -1)
                                  for i in range(lm.shape[1])], 1)
                    ok = bool(np.isfinite(p).all())
                row.append(dict(points=p, ok=ok, force=force, qvel_max=qv))
            preds.append(row)
        return preds, contacts
