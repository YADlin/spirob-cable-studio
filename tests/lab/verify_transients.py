"""Recorded moves end to end with synthetic frames of the black-strip print; no hardware.

Packets like the Lab's video reader receives (frame + per-axis encoder rows on one
clock) are fed to the TransientRecorder during a move, stored beside the held pose,
measured with marker dots and written as transient.json for lab/identify.

Run: QT_QPA_PLATFORM=offscreen python tests/verify_transients.py [keep_dir]
"""
import base64, copy, io, json, os, sys, tempfile
from pathlib import Path
import numpy as np
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT)); os.chdir(ROOT)
import cv2
from PIL import Image
from spirob.analysis.comparator import Comparator
from spirob.campaign.runner import expand_plan, TransientRecorder
from spirob.campaign.storage import CampaignStore
from spirob.campaign.transients import measure_transients
from spirob.vision.centreline import START_TO_J002_MM
from spirob.ui.interface import QApplication, recorded_packet
from spirob.sim.model import SpiRobModel

XML = 'rig/model/v1_20261013/spirob_robot.xml'
cfg = dict(json.loads(Path('src/spirob/ui/lab_defaults.json').read_text()),model='rig/model/v1_20261013/spirob_robot.xml'); cfg['model'] = XML
cfg.pop('camera_calibration', None)            # synthetic camera: the rig's real calibration does not apply
fit = json.loads(Path('rig/calibration/new_model_initial.json').read_text())
engine = Comparator(cfg, fit)
PPM = engine.p['pixels_per_m']
T0 = np.array([120., 540.])
ROT = np.array([[0., 1.], [-1., 0.]])        # robot drawn pointing across the 1920 px width so it fits
M = SpiRobModel(XML)
IDS = list(M.names[1:]) + ['tip']
M.equilibrium(M.controls([0., 0.]), k2=.18)
_J = np.vstack([M.base_point(), M.joint_curve()]) @ ROT.T * PPM + T0
cfg['centreline'] = dict(start_px=(_J[1] - (_J[1] - _J[0]) / np.linalg.norm(_J[1] - _J[0]) * START_TO_J002_MM / 1000 * PPM).tolist())
app = QApplication.instance() or QApplication([])


def render(disp, seed=0, T=T0):
    """White elements on a grey board with the black TPU strip down the middle (1 Dec 2026 print)."""
    rng = np.random.default_rng(seed)
    M.equilibrium(M.controls(disp), k2=.18)
    J = np.vstack([M.base_point(), M.joint_curve()]) @ ROT.T * PPM + np.array(T)
    img = np.clip(np.full((1080, 1920, 3), (120, 95, 70), float) + rng.normal(0, 5, (1080, 1920, 3)), 0, 255).astype(np.uint8)
    widths = np.linspace(110, 30, len(J) - 1)
    for k, (p, q) in enumerate(zip(J[:-1], J[1:])):
        cv2.line(img, tuple(np.round(p).astype(int)), tuple(np.round(q).astype(int)), (195, 200, 205), int(widths[k]))
    # The strip starts START_TO_J002_MM before j_002, inside the clamp, and ends at the tip.
    u = (J[1] - J[0]) / np.linalg.norm(J[1] - J[0])
    start = J[1] - u * START_TO_J002_MM / 1000 * PPM
    strip = np.vstack([start, J[1:]])
    clamp = np.round(start - u * 25).astype(int)                   # white clamp around the strip's top end
    cv2.rectangle(img, tuple(clamp - 70), tuple(clamp + np.array([70, 35])), (235, 235, 235), -1)
    cv2.polylines(img, [np.round(strip * 8).astype(np.int32)], False, (10, 10, 10), 3, cv2.LINE_AA, shift=3)
    centres = J[1:]                                     # j_002 … tip
    ok, jpeg = cv2.imencode('.jpg', cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0), cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 92])
    return jpeg.tobytes(), centres


rest = cfg['motion_profile']['rest_lengths_mm']
inverse = np.argsort(engine.mapping)          # model cable -> drive axis


def lengths_for(d_model):
    """Drive lengths whose Lab mapping gives this model displacement."""
    d_axis = (np.asarray(d_model) * engine.mapping_signs)[inverse]
    return np.asarray(rest) + d_axis


def D_at(t, t0=10.3, speed=5.):
    """Model displacement during a move to D = 20 mm at 5 mm/s per cable."""
    a = np.clip((t - t0) * speed, 0, 10.)
    return np.array([-a, a])


keep = Path(sys.argv[1]) if len(sys.argv) > 1 else None
with tempfile.TemporaryDirectory() as td:
    parent = keep or Path(td)
    row = dict(mode='Difference', x=20., y=sum(rest) / 2, s1=5., s2=5., steps=1, label='move')
    plan = expand_plan([row], rest, rest, 70)
    store = CampaignStore.create(parent, plan, [row], dict(packet=recorded_packet(cfg, 2), parameters=copy.deepcopy(engine.p),
                                 d2=engine.d2, setup=engine.setup(), displayed_age_s=0., recorded_demo=True), cfg, fit, 'manual')
    pose = plan['poses'][0]
    rec = TransientRecorder()
    rec.start(0, pose, 10.0)
    motor, truth = [], {}
    for k in range(80):                                # encoders: each axis every 0.2 s, axes 0.1 s apart
        for axis in (0, 1):
            t = 9.0 + .2 * k + .1 * axis
            L = lengths_for(D_at(t))[axis]
            motor.append(dict(axis=axis, t_s=t, length_mm=float(L), target_mm=float(lengths_for(D_at(1e9))[axis]),
                              state='MOVING' if 10.3 < t < 12.3 else 'HOLDING', velocity_mm_s=0.))
    frames_t = np.arange(10.0, 10.0 + pose['travel_s'] + pose['settle_s'] + 1.2, 1 / 15)
    for i, t in enumerate(frames_t):                  # the reader sees ~15 packets/s
        jpeg, centres = render(D_at(t), seed=i)
        truth[1000 + i] = centres
        packet = dict(t_s=float(t), frame_index=1000 + i, image_b64=base64.b64encode(jpeg).decode(),
                      motor=[r for r in motor if t - 8 <= r['t_s'] <= t + .3], session=store.doc['session'],
                      rest_lengths_mm=rest)
        rec.add(dict(packet=packet))
        rec.add(dict(packet=packet))                  # the same frame twice is kept once
    record = rec.finish(0)
    assert record and record['complete'] and not record['truncated'], record and {k: record[k] for k in ('complete', 'truncated')}
    assert len(record['frames']) == len({f['frame_index'] for f in record['frames']})
    print(f"PASS recorder: {len(record['frames'])} frames, {len(record['motor'])} encoder rows in "
          f"[{record['window_s'][0]:.2f}, {record['window_s'][1]:.2f}] s", flush=True)
    # The return pose is never recorded.
    rec.start(1, plan['poses'][-1], 20.); assert rec.finish(1) is None

    held = recorded_packet(cfg, 2)
    store.capture(0, dict(packet=held, parameters=copy.deepcopy(engine.p), d2=engine.d2, setup=engine.setup(),
                          displayed_age_s=0., recorded_demo=True), pose)
    info = store.save_transient(0, record)
    assert info['frames'] == len(record['frames']) and store.doc['transient_bytes'] > 0
    try:
        store.save_transient(0, dict(record, frames=record['frames'] * 400))
    except ValueError as exc:
        assert 'budget' in str(exc)
    else:
        raise AssertionError('move-recording budget not enforced')
    print(f"PASS storage: {info['frames']} frames, {info['bytes'] / 1e6:.1f} MB beside pose 1", flush=True)

    rows = measure_transients(store)
    doc = json.loads((store.root / 'poses/0001/transient.json').read_text())
    assert rows[0]['measured'] == len(record['frames']) and not doc['failures'], doc['failures'][:3]
    errs = []
    for fr in doc['frames']:
        cent = truth[fr['frame_index']]
        for name, p in zip(fr['landmark_ids'], fr['points_px']):
            errs.append(float(np.linalg.norm(np.asarray(p) - cent[IDS.index(name)])))
        assert np.allclose(fr['displacement_mm'], D_at(fr['t_s']), atol=.25), (fr['t_s'], fr['displacement_mm'])
    worst, med = max(errs), float(np.median(errs))
    assert med < 1. and worst < 3., (med, worst)        # 3 px = 0.7 mm here; smoothing rounds the strip's corners
    d = np.array([m['displacement_mm'] for m in doc['motor']])
    assert len(d) > 40 and np.all(np.diff(d[:, 1]) >= -1e-9)
    print(f"PASS measurement: {len(doc['frames'])} frames, centre-line joints median {med:.2f} px, worst {worst:.2f} px from truth, "
          f"encoder displacement matches the move within 0.25 mm (axis skew removed)", flush=True)
    if keep:
        print('Campaign kept at', store.root)
print('All recorded-move checks passed')
