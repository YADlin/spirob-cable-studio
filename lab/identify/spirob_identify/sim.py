"""Batched rollouts on the GPU (MuJoCo-Warp) and the matching CPU reference.

One *world* = one (candidate parameter vector, segment) pair. Every world first holds
its segment's starting cable lengths for ``settle_s`` (so it reaches equilibrium),
then replays the segment's measured cable lengths. Landmarks are recorded at a fixed
stride during the replay and at the very end; the host interpolates them to the
observation times. A held pose is read from the final record.

Model fields that vary per candidate (stiffness, damping, friction, routing sites,
cable kp) are per-world arrays that are allocated once and overwritten in place, so
the captured CUDA graph stays valid between CMA-ES generations.
"""
import copy
import numpy as np
import mujoco
import mujoco_warp as mjw
import warp as wp

SLACK_MM = 50.          # pay-out that keeps the lengthened cable slack (same as the Lab)
FIELDS = ('jnt_stiffness', 'dof_damping', 'dof_frictionloss', 'site_pos', 'actuator_gainprm', 'actuator_biasprm',
          'qpos_spring')


@wp.kernel
def _set_ctrl(schedule: wp.array3d(dtype=float), counter: wp.array(dtype=int), ctrl: wp.array2d(dtype=float)):
    w, u = wp.tid()
    ctrl[w, u] = schedule[counter[0], w, u]


@wp.kernel
def _record(counter: wp.array(dtype=int), rec_index: wp.array(dtype=int), xanchor: wp.array2d(dtype=wp.vec3),
            site_xpos: wp.array2d(dtype=wp.vec3), tip: int, rec: wp.array3d(dtype=wp.vec3)):
    w, j = wp.tid()
    r = rec_index[counter[0]]
    if r >= 0:
        if j < xanchor.shape[1] - 1:
            rec[r, w, j] = xanchor[w, j + 1]
        else:
            rec[r, w, j] = site_xpos[w, tip]


@wp.kernel
def _peak(nefc: wp.array(dtype=int), peak: wp.array(dtype=int)):
    w = wp.tid()
    peak[w] = wp.max(peak[w], nefc[w])


@wp.kernel
def _advance(counter: wp.array(dtype=int)):
    counter[0] = counter[0] + 1


class Plane:
    """The Lab's model plane: origin at link_002, lateral and along-backbone axes."""

    def __init__(self, mjm):
        d = mujoco.MjData(mjm)
        mujoco.mj_forward(mjm, d)
        self.origin = d.body('link_002').xpos.copy()
        vertical = d.site('tip_site').xpos - d.xanchor[0]
        vertical /= np.linalg.norm(vertical)
        normal = d.xaxis[1].copy()
        lateral = np.cross(vertical, normal); lateral /= np.linalg.norm(lateral)
        self.lateral, self.vertical = lateral, np.cross(normal, lateral)
        self.neutral_lengths = d.actuator_length.copy()
        self.tip = mjm.site('tip_site').id

    def project_mm(self, xyz):
        rel = np.asarray(xyz) - self.origin
        return np.stack([rel @ self.lateral, rel @ self.vertical], -1) * 1000.


def landmarks_for(joints_mm, mode):
    """joints_mm (..., njnt, 2) = j_002..j_N + tip -> the segment's landmark set."""
    if mode == 'joints':
        return joints_mm
    return .5 * (joints_mm[..., :-1, :] + joints_mm[..., 1:, :])


def neutral_lengths(mjm, site_pos=None):
    """Cable lengths [m] in the straight rest pose for one candidate's routing sites.

    The Lab measures displacement from the declared straight rest, so each candidate's
    own rest length is the reference (moving the routing holes changes it)."""
    m = mjm if site_pos is None else _with_sites(mjm, site_pos)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return d.actuator_length.copy()


def _with_sites(mjm, site_pos):
    m = copy.deepcopy(mjm)
    m.site_pos[:] = site_pos
    return m


def control(neutral, disp_mm, gain, offset_mm, antagonist='slack'):
    """Cable lengths [m] for MuJoCo from measured displacement [mm] (..., 2).

    neutral: (2,) straight-pose cable lengths of this candidate [m].

    gain/offset: (2,) per cable. With antagonist='slack' the cable that is lengthened at
    the segment's largest difference gets SLACK_MM extra, held for the whole segment
    (the Lab's rule for held poses, made continuous for moves).
    """
    d = np.asarray(disp_mm, float) * gain + offset_mm
    if antagonist == 'slack':
        D = d[..., 0] - d[..., 1]
        i = int(np.argmax(np.abs(D))) if d.ndim > 1 else 0
        ref = d[i] if d.ndim > 1 else d
        j = int(np.argmax(ref))
        d = d.copy()
        d[..., j] = np.maximum(d[..., j], SLACK_MM)
    elif antagonist != 'taut':
        raise ValueError("antagonist must be 'slack' or 'taut'")
    return np.asarray(neutral) + d / 1000.


RAMP_S = .8      # settle: move from rest to the segment's start over this time, then hold


def settle_schedule(neutral, start_ctrl, settle_steps, dt, ramp_s=RAMP_S):
    """(settle_steps, nu) cable lengths: a ramp from rest to start_ctrl, then a hold.

    A step change of 30+ mm in one physics step throws the body around, makes links
    collide and can blow up the simulation; the rig itself moves at a few mm/s. The
    ramp keeps the settle on the same (quasi-static) branch the real robot follows.
    """
    t = (np.arange(settle_steps) + 1) * dt
    a = np.clip(t / ramp_s, 0., 1.)[:, None]
    neutral = np.asarray(neutral)
    return neutral + a * (np.asarray(start_ctrl) - neutral)


class BatchSim:
    def __init__(self, mjm, nworld, settle_s=1.5, replay_s=0., frame_dt=1 / 30., njmax=1024, naconmax=None):
        self.mjm = mjm
        self.dt = float(mjm.opt.timestep)
        self.nworld = nworld
        self.settle_steps = int(round(settle_s / self.dt))
        self.replay_steps = int(round(replay_s / self.dt))
        self.nsteps = self.settle_steps + self.replay_steps
        self.plane = Plane(mjm)
        self.nlm = mjm.njnt                    # j_002..j_N plus tip
        stride = max(1, int(round(frame_dt / self.dt)))
        rec_steps = list(range(self.settle_steps - 1, self.nsteps, stride))
        if rec_steps[-1] != self.nsteps - 1:
            rec_steps.append(self.nsteps - 1)
        self.rec_t = (np.array(rec_steps) - (self.settle_steps - 1)) * self.dt   # 0 = start of replay
        index = np.full(self.nsteps + 1, -1, np.int32)
        index[np.array(rec_steps)] = np.arange(len(rec_steps))
        mjd = mujoco.MjData(mjm)
        self.m = mjw.put_model(mjm)
        self.d = mjw.put_data(mjm, mjd, nworld=nworld, njmax=njmax,
                              naconmax=naconmax if naconmax is not None else 96 * nworld)
        # Strong curls bring links into self-contact (seen on the rig at D = ±70 mm), so the
        # contact and constraint buffers are sized for that, not for free bending.
        for name in FIELDS:
            src = getattr(self.m, name)
            setattr(self.m, name, wp.array(np.repeat(src.numpy(), nworld, axis=0), dtype=src.dtype))
        self.schedule = wp.zeros((self.nsteps + 1, nworld, mjm.nu), dtype=float)
        self.counter = wp.zeros(1, dtype=int)
        self.rec_index = wp.array(index, dtype=int)
        self.rec = wp.zeros((len(rec_steps), nworld, self.nlm), dtype=wp.vec3)
        self.njmax = njmax
        self.peak = wp.zeros(nworld, dtype=int)       # most constraint rows a world needed
        self._step_once()                      # compile kernels outside the capture
        mjw.reset_data(self.m, self.d)
        self.counter.zero_()
        with wp.ScopedCapture() as capture:
            self._step_once()
        self.graph = capture.graph

    def _step_once(self):
        wp.launch(_set_ctrl, dim=(self.nworld, self.mjm.nu), inputs=[self.schedule, self.counter, self.d.ctrl])
        mjw.step(self.m, self.d)
        wp.launch(_record, dim=(self.nworld, self.nlm),
                  inputs=[self.counter, self.rec_index, self.d.xanchor, self.d.site_xpos, self.plane.tip, self.rec])
        wp.launch(_peak, dim=self.nworld, inputs=[self.d.nefc, self.peak])
        wp.launch(_advance, dim=1, inputs=[self.counter])

    def run(self, fields, schedule):
        """fields: name -> (nworld, ...) arrays; schedule: (nsteps, nworld, nu) cable lengths [m].

        Returns dict(joints_mm (nrec, nworld, njnt, 2), t (nrec,), qvel_max (nworld,),
        force (nworld, nu), contacts (int))."""
        for name, value in fields.items():
            dst = getattr(self.m, name)
            wp.copy(dst, wp.array(np.ascontiguousarray(value, np.float32), dtype=dst.dtype))
        sched = np.empty((self.nsteps + 1, self.nworld, self.mjm.nu), np.float32)
        sched[:self.nsteps] = schedule
        sched[self.nsteps] = schedule[-1]
        wp.copy(self.schedule, wp.array(sched, dtype=float))
        mjw.reset_data(self.m, self.d)
        self.counter.zero_()
        self.peak.zero_()
        for _ in range(self.nsteps):
            wp.capture_launch(self.graph)
        wp.synchronize()
        xyz = self.rec.numpy()
        return dict(joints_mm=self.plane.project_mm(xyz), t=self.rec_t,
                    qvel_max=np.abs(self.d.qvel.numpy()).max(1), force=self.d.actuator_force.numpy(),
                    contacts=int(self.d.nacon.numpy()[0]),
                    overflow=self.peak.numpy() >= self.njmax)   # rows were dropped: result not trusted


def cpu_rollout(mjm, ctrl_schedule, dt_record=None):
    """Reference rollout on CPU MuJoCo for one world: (nsteps, nu) -> joints_mm at the end."""
    plane = Plane(mjm)
    d = mujoco.MjData(mjm)
    for row in ctrl_schedule:
        d.ctrl[:] = row
        mujoco.mj_step(mjm, d)
    xyz = np.vstack([d.xanchor[1:], d.site_xpos[plane.tip]])
    return plane.project_mm(xyz), dict(qvel_max=float(np.abs(d.qvel).max()), force=d.actuator_force.copy(),
                                       contacts=int(d.ncon))


def timestep_check(xml, segments, fine_dt=1e-4, coarse_dt=2e-3, settle_s=2.0, frame_dt=1 / 30.):
    """Landmark difference [mm] between the fitting timestep and the XML's fine timestep.

    Runs every segment on CPU MuJoCo (XML parameters, implicitfast) at both timesteps and
    compares landmarks at the observation times. Static poses compare the final state.
    """
    import mujoco as mj
    # Record both runs at the same instants: a frame period that is a whole number of both steps.
    frame_dt = coarse_dt * max(1, round(frame_dt / coarse_dt))
    rows = []
    for seg in segments:
        traces = {}
        for dt in (fine_dt, coarse_dt):
            m = mj.MjModel.from_xml_path(str(xml)); m.opt.timestep = dt
            m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
            L0 = neutral_lengths(m)
            n_settle = int(round(settle_s / dt))
            replay = seg.t_in[-1] if seg.kind == 'transient' else 0.
            n = n_settle + int(round(replay / dt))
            t_rep = (np.arange(n) - n_settle + 1) * dt
            disp = np.stack([np.interp(np.clip(t_rep, 0, None), seg.t_in, seg.disp_mm[:, u]) for u in range(2)], -1)
            ctrl = control(L0, disp, np.ones(2), np.zeros(2))
            ctrl[:n_settle] = settle_schedule(L0, ctrl[n_settle - 1], n_settle, dt)
            plane = Plane(m); d = mj.MjData(m)
            stride = max(1, int(round(frame_dt / dt)))
            t_rec, rec = [], []
            for i in range(n):
                d.ctrl[:] = ctrl[i]
                mj.mj_step(m, d)
                if i >= n_settle - 1 and ((i - n_settle + 1) % stride == 0 or i == n - 1):
                    t_rec.append(t_rep[i]); rec.append(plane.project_mm(np.vstack([d.xanchor[1:], d.site_xpos[plane.tip]])))
            traces[dt] = (np.array(t_rec), np.array(rec))
        (tf, rf), (tc, rc) = traces[fine_dt], traces[coarse_dt]
        rc_on_f = np.stack([np.stack([np.interp(tf, tc, rc[:, j, a]) for a in range(2)], -1)
                            for j in range(rc.shape[1])], 1)
        diff = np.linalg.norm(rc_on_f - rf, axis=-1)
        rows.append(dict(label=seg.label, kind=seg.kind, max_mm=float(diff.max()), final_mm=float(diff[-1].max())))
    return rows
