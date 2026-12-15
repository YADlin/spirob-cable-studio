"""Joints on recorded campaign moves -> poses/NNNN/transient.json. No hardware.

For every pose with a recorded move (poses/NNNN/transient/transient_raw.json, written
during the campaign when "Record moves" was ticked) the joints are measured on each
frame (default: the black TPU centre strip, centreline.py; or marker dots), the encoder lengths are interpolated to each frame time (per axis, so the
~0.1 s read skew between the two drives is removed) and converted to model-cable
displacement with the Lab's own mapping and signs.

The output is the input of lab/identify stage B (damping)::

    {"mode": "joints" (centre strip) | "centres" (marker dots),
     "motor":  [{"t_s", "displacement_mm": [d0, d1]}, ...],   # every 50 ms over the move
     "frames": [{"t_s", "frame_index", "landmark_ids", "points_px"}, ...],
     "failures": [{"frame_index", "t_s", "reason"}, ...]}

Run: python campaign_transients.py <campaign folder>   (or the campaign window button)
"""
import io
import json
import sys
from pathlib import Path
import numpy as np
from PIL import Image
from spirob.analysis.comparator import Comparator, inputs_at
from spirob.campaign.storage import CampaignStore, atomic, digest, encoded
from spirob.vision.centreline import CentrelineTracker
from spirob.vision.dot_tracking import DotTracker, expected_spacing_px
from spirob.sim.model import SpiRobModel

GRID_S = .05


class TransientsCancelled(Exception):
    pass


def measure_transients(store, progress=None, cancel=None, method='centreline'):
    if method not in ('centreline', 'dots'):
        raise ValueError("method must be 'centreline' or 'dots'")
    store.verify_model()
    config = store.config()
    engine = Comparator(config, store.doc['fit'])
    model = SpiRobModel(config['model'])
    spacing = expected_spacing_px(model, engine.p['pixels_per_m'])

    def new_tracker(previous=None):
        if method == 'centreline':
            return CentrelineTracker(model, config, engine.setup())
        return DotTracker(spacing, config.get('marker_base_px') if previous is None else previous.base_hint)
    max_gap = config['live']['max_input_gap_s']
    poses = [p for p in store.doc['poses'] if p.get('transient')]
    rows = []
    for n, pose in enumerate(poses):
        if cancel is not None and cancel.is_set():
            raise TransientsCancelled('Stopped; moves already measured are saved.')
        folder = store.path(pose['path'])
        raw = json.loads((folder / 'transient' / 'transient_raw.json').read_text())
        rest = raw.get('rest_lengths_mm') or json.loads((folder / 'snapshot.json').read_text())['packet']['rest_lengths_mm']
        packet = dict(motor=raw['motor'], rest_lengths_mm=rest)
        tracker = new_tracker()
        frames, failures = [], []
        for f in raw['frames']:
            jpeg = (folder / 'transient' / f['file']).read_bytes()
            try:
                if digest(jpeg) != f['sha256']:
                    raise ValueError('frame changed since recording')
                rgb = np.array(Image.open(io.BytesIO(jpeg)).convert('RGB'))
                measured = tracker.update(rgb)
                lengths, _ = inputs_at(packet, f['t_s'], max_gap)
                obs = engine.observation(measured, lengths, packet)
                frames.append(dict(t_s=f['t_s'], frame_index=f['frame_index'], landmark_ids=obs['landmark_ids'],
                                   points_px=obs['points_px'], displacement_mm=obs['displacement_mm']))
            except ValueError as exc:
                failures.append(dict(frame_index=f['frame_index'], t_s=f['t_s'], reason=str(exc)))
                tracker = new_tracker(tracker)
        motor = []
        t0, t1 = raw['window_s']
        for t in np.arange(t0, t1 + 1e-9, GRID_S):
            try:
                lengths, _ = inputs_at(packet, float(t), max_gap)
            except ValueError:
                continue
            d = (lengths - np.asarray(rest))[engine.mapping] * engine.mapping_signs
            motor.append(dict(t_s=float(t), displacement_mm=d.tolist()))
        doc = dict(kind='spirob_transient', schema=1, pose=pose['number'],
                   mode='joints' if method == 'centreline' else 'centres', method=method, motor=motor,
                   frames=frames, failures=failures, window_s=raw['window_s'], sent_t_s=raw['sent_t_s'],
                   recording=dict(truncated=raw['truncated'], complete=raw['complete'], frames=len(raw['frames'])),
                   source=f'{method} on recorded move frames; encoder lengths interpolated per axis to each time',
                   pixels='raw image pixels; lab/identify converts them with the lens + plane calibration')
        atomic(folder / 'transient.json', encoded(doc))
        rows.append(dict(pose=pose['number'], frames=len(raw['frames']), measured=len(frames), failed=len(failures),
                         motor_samples=len(motor), complete=raw['complete']))
        if progress:
            progress(n + 1, len(poses), 'Measuring recorded moves')
    return rows


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    for r in measure_transients(CampaignStore(Path(sys.argv[1]), recover=False)):
        print(f"pose {r['pose']:3d}: {r['measured']}/{r['frames']} frames measured, {r['failed']} failed, "
              f"{r['motor_samples']} encoder samples{'' if r['complete'] else ' (recording incomplete)'}")
