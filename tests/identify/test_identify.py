"""Checks that need no robot. GPU tests skip when no CUDA device is visible."""
import copy
from pathlib import Path
import numpy as np
import pytest
import mujoco
from spirob.identify.camera import CameraMap, undistort
from spirob.identify.data import Segment, estimate_sigma, landmark_names, load_campaign
from spirob.identify.export import export_xml, fitted_name
from spirob.identify.lab import DEFAULT_XML, LAB, cma_minimize
from spirob.paths import runs_root
from spirob.identify.loss import huber
from spirob.identify.params import ParamSet, load_model
from spirob.identify.sim import SLACK_MM, control, neutral_lengths, settle_schedule

TODAY = runs_root() / 'session_c99cd247f49c4631ac419fead02d3f1e/campaigns/campaign_20261201T121517Z_895d4f'


@pytest.fixture(scope='module')
def mjm():
    return load_model(DEFAULT_XML)


def test_similarity_map_inverts_the_lab_forward_map():
    setup = dict(pixels_per_m=1600., rotation_rad=-.02, translation_x_px=674., translation_y_px=183.)
    xy = np.array([[0., 0.], [.01, .05], [-.03, .2]])                       # model plane [m]
    c, s = np.cos(setup['rotation_rad']), np.sin(setup['rotation_rad'])
    px = setup['pixels_per_m'] * (xy @ np.array([[c, -s], [s, c]]).T) + [674., 183.]   # Lab fitting.predict
    mm = CameraMap.from_lab_setup(setup).to_plane_mm(px)
    assert np.allclose(mm, xy * 1000, atol=1e-9)


def test_undistort_inverts_brown_conrady():
    K = np.array([[900., 0, 640], [0, 900., 360], [0, 0, 1]])
    dist = [-.25, .08, .001, -.0005, -.01]
    und = np.array([[100., 80.], [640., 360.], [1200., 700.], [300., 650.]])
    x, y = (und[:, 0] - 640) / 900, (und[:, 1] - 360) / 900
    r2 = x * x + y * y
    k1, k2, p1, p2, k3 = dist
    rad = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    distorted = np.c_[xd * 900 + 640, yd * 900 + 360]
    assert np.allclose(undistort(distorted, K, dist), und, atol=1e-3)


def test_start_vector_reproduces_the_xml(mjm):
    params = ParamSet(mjm, 'ABCFR')
    fields, t = params.fields(params.x0()[None])
    for name, value in fields.items():
        # The damping law reproduces the XML's 6-significant-figure damping to ~1e-5.
        rtol = 1e-4 if name == 'dof_damping' else 1e-6
        assert np.allclose(value[0], getattr(mjm, name), rtol=rtol, atol=1e-12), name
    assert np.allclose(t['gain'], 1) and np.allclose(t['offset_mm'], 0)
    assert params.penalty(params.x0()[None])[0] == 0


def test_stage_a_leaves_damping_routing_and_kp_alone(mjm):
    params = ParamSet(mjm, 'A')
    assert all(n.startswith(('log_k_', 'gain_', 'offset_')) for n in params.names)
    x = params.x0() + .3
    f, _ = params.fields(x[None])
    assert np.allclose(f['dof_damping'][0], mjm.dof_damping)
    assert np.allclose(f['site_pos'][0], mjm.site_pos)
    assert np.allclose(f['actuator_gainprm'][0], mjm.actuator_gainprm)
    assert f['jnt_stiffness'][0, 0] == mjm.jnt_stiffness[0] and f['jnt_stiffness'][0, 1] == mjm.jnt_stiffness[1]


def test_prior_residuals_match_penalty(mjm):
    params = ParamSet(mjm, 'AR')
    rng = np.random.default_rng(0)
    for _ in range(5):
        x = params.x0() + rng.normal(0, .3, len(params.names))
        assert np.isclose(.5 * np.sum(params.prior_residuals(x) ** 2), params.penalty(x[None])[0])


def test_routing_scale_moves_only_its_cable_and_changes_rest_length(mjm):
    params = ParamSet(mjm, 'R')
    x = params.x0(); x[params.names.index('arm_0')] = 1.1
    f, _ = params.fields(x[None])
    moved = np.where(np.any(f['site_pos'][0] != mjm.site_pos, axis=1))[0]
    names = {mjm.site(i).name for i in moved}
    assert names and all(n.startswith('c0_') for n in names)
    L = neutral_lengths(mjm, f['site_pos'][0]); L0 = neutral_lengths(mjm)
    assert L[1] == pytest.approx(L0[1]) and L[0] != pytest.approx(L0[0], abs=1e-7)


def test_control_slack_rule_and_ramp():
    L0 = np.array([.25, .25])
    ctrl = control(L0, np.array([-20., 20.]), np.array([.9, .9]), np.array([1., 0.]))
    assert ctrl[0] == pytest.approx(.25 + (-18 + 1) / 1000)
    assert ctrl[1] == pytest.approx(.25 + SLACK_MM / 1000)                    # lengthened cable kept slack
    sched = settle_schedule(L0, ctrl, 1000, 2e-3)
    assert np.allclose(sched[0], L0 + (ctrl - L0) * 2e-3 / .8) and np.allclose(sched[-1], ctrl)


def test_huber():
    assert huber(np.array([2.]))[0] == 2.
    assert huber(np.array([5.]))[0] == pytest.approx(3 * (5 - 1.5))


def test_sigma_from_repeated_poses():
    names = landmark_names(19, 'joints')
    rng = np.random.default_rng(1)
    segs = []
    for i in range(30):
        obs = rng.normal(0, .7, (1, len(names), 2)) + np.arange(len(names))[None, :, None]
        segs.append(Segment('c', i, 'ref', 'static', 'joints', np.zeros(1), np.zeros((1, 2)),
                            np.array([np.inf]), obs, np.ones((1, len(names)), bool)))
    sigma, groups, _ = estimate_sigma(segs)
    assert groups == 1 and sigma == pytest.approx(.7, rel=.1)


def test_batched_cmaes_matches_serial_path():
    f = lambda x: float(np.sum((x - .3) ** 2))
    fb = lambda X: np.sum((X - .3) ** 2, axis=1)
    a = cma_minimize(f, np.zeros(4), -np.ones(4), np.ones(4), seed=2, max_evaluations=600)
    b = cma_minimize(None, np.zeros(4), -np.ones(4), np.ones(4), seed=2, max_evaluations=600, f_batch=fb)
    assert np.allclose(a['x'], b['x']) and b['f'] < 1e-6 and len(b['stats']) == b['generations'] + 1


def test_export_writes_a_loadable_versioned_xml(tmp_path, mjm):
    params = ParamSet(mjm, 'AB')
    x = params.x0() + .1
    m = mujoco.MjModel.from_xml_path(str(DEFAULT_XML))
    params.apply_cpu(m, x)
    out = export_xml(DEFAULT_XML, m, params, x, tmp_path / fitted_name('9.9'), dict(tool_version='t', date='d'))
    assert out.name.startswith('spirob_robot_v9.9_') and out.name.endswith('.xml')
    back = mujoco.MjModel.from_xml_path(str(out))                            # meshes resolve from tmp_path
    assert np.allclose(back.jnt_stiffness, m.jnt_stiffness, rtol=1e-12)
    assert np.allclose(back.dof_damping, m.dof_damping, rtol=1e-12)
    assert back.jnt_stiffness[0] == mjm.jnt_stiffness[0]
    with pytest.raises(FileExistsError):
        export_xml(DEFAULT_XML, m, params, x, out, {})


@pytest.mark.skipif(not TODAY.exists(), reason='campaign of 1 Dec 2026 not on this machine')
def test_real_campaign_loads_read_only(mjm):
    before = (TODAY / 'campaign.json').stat().st_mtime_ns
    camp = load_campaign(TODAY, mjm.njnt)
    assert (TODAY / 'campaign.json').stat().st_mtime_ns == before
    assert len(camp.segments) == 16 and not camp.calibrated
    assert any('720p' in w for w in camp.warnings)
    for seg in camp.segments:                                                # first landmark j_002 sits at the base
        assert np.linalg.norm(seg.obs_mm[0, 0]) < 15


def _cuda():
    try:
        import warp as wp
        wp.init()
        return wp.get_cuda_device_count() > 0
    except Exception:
        return False


@pytest.mark.skipif(not _cuda(), reason='no CUDA device visible')
def test_gpu_rollout_matches_cpu(mjm):
    from spirob.identify.loss import Evaluator
    from spirob.identify.sim import cpu_rollout, landmarks_for
    params = ParamSet(mjm, 'A')
    names = landmark_names(mjm.njnt, 'joints')
    segs = [Segment('t', i, 'p', 'static', 'joints', np.zeros(1), np.array([d]), np.array([np.inf]),
                    np.zeros((1, len(names), 2)), np.ones((1, len(names)), bool))
            for i, d in enumerate([[-20., 20.], [0., -15.], [10., -10.]])]
    x = params.x0() + .2
    ev = Evaluator(mjm, params, segs, 1., 2)
    preds, _ = ev.predictions(np.vstack([x, x]))
    m2 = copy.deepcopy(mjm)
    g, o = params.apply_cpu(m2, x)
    L0 = neutral_lengths(m2)
    steps = int(round(2.0 / m2.opt.timestep))
    for seg, p in zip(segs, preds[0]):
        j, _ = cpu_rollout(m2, settle_schedule(L0, control(L0, seg.disp_mm[0], g, o), steps, m2.opt.timestep))
        assert np.max(np.linalg.norm(landmarks_for(j, 'joints') - p['points'][0], axis=-1)) < .01


def test_transient_file_from_the_lab_loads(tmp_path):
    names = landmark_names(19, 'centres')
    doc = dict(mode='centres',
               motor=[dict(t_s=10. + .05 * i, displacement_mm=[-.25 * i, .25 * i]) for i in range(41)],
               frames=[dict(t_s=10.1 + i / 15, frame_index=i, landmark_ids=names[:15],
                            points_px=[[100. + j, 200. + i] for j in range(15)]) for i in range(20)])
    path = tmp_path / 'transient.json'; path.write_text(__import__('json').dumps(doc))
    cam = CameraMap.from_lab_setup(dict(pixels_per_m=1600., rotation_rad=0., translation_x_px=0., translation_y_px=0.))
    from spirob.identify.data import load_transient
    seg = load_transient(path, cam, 19, 'c', dict(number=3, command=dict(label='step')))
    assert seg.kind == 'transient' and seg.t_in[0] == 0 and seg.t_obs[0] == pytest.approx(.1)
    assert seg.mask.sum(1).tolist() == [15] * 20 and not seg.mask[:, 15:].any()
    assert seg.obs_mm[0, 0, 0] == pytest.approx(100 / 1.6)
