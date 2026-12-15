"""Campaign data as simulation segments.

A *segment* is one stretch of input and response:

* ``static``: a held pose. Input = the measured cable displacement at the hold
  (encoder lengths around the photograph, as the Lab stores them), response = the
  landmark positions in that photograph.
* ``transient``: a move. Input = measured cable displacement over time, response =
  landmarks in every frame. Produced by the planned Lab transient capture
  (``poses/NNNN/transient.json``); until that exists only synthetic transients occur.

Landmarks are expressed in millimetres in the model's bending plane. Cable
displacements are in millimetres in the model's cable order (the Lab has already
applied its cable mapping and signs when it stored ``displacement_mm``).
"""
import json
from dataclasses import dataclass, field
from pathlib import Path
import numpy as np
from .camera import CameraMap
from .lab import CampaignStore


@dataclass
class Segment:
    campaign: str
    number: int
    label: str
    kind: str                      # 'static' | 'transient'
    mode: str                      # 'joints' | 'centres'
    t_in: np.ndarray               # (n_in,) s, input sample times (static: [0])
    disp_mm: np.ndarray            # (n_in, 2) measured cable displacement, model order
    t_obs: np.ndarray              # (n_obs,) s, observation times (static: [inf] = settled)
    obs_mm: np.ndarray             # (n_obs, n_landmarks, 2)
    mask: np.ndarray               # (n_obs, n_landmarks) bool
    role: str = 'measurement'
    commanded_mm: list | None = None
    extra: dict = field(default_factory=dict)

    @property
    def n_points(self):
        return int(self.mask.sum())


@dataclass
class Campaign:
    name: str
    root: str | None
    segments: list
    camera: CameraMap | None
    warnings: list
    meta: dict = field(default_factory=dict)

    @property
    def calibrated(self):
        return self.camera is None or self.camera.calibrated


def landmark_names(njnt, mode):
    """Landmark list for the model (joint 1 is the clamp and is not a landmark)."""
    joints = [f'j_{i:03d}' for i in range(2, njnt + 1)] + ['tip']
    if mode == 'joints':
        return joints
    return ['link_' + j.split('_')[-1] for j in joints[:-1]]


def load_campaign(root, njnt, camera_file=None, include_returns=False):
    """Read one Lab campaign folder (read-only) into static segments."""
    store = CampaignStore(root, recover=False)
    doc = store.doc
    warnings = []
    setup = doc['config'].get('comparison_setup') or doc['fit']['candidate']['parameters']
    shapes = {tuple(p['observation']['image_shape']) for p in doc['poses']
              if p['observation'] is not None and p['observation'].get('image_shape')}
    image_shape = shapes.pop() if len(shapes) == 1 else None
    if camera_file:
        camera = CameraMap.from_file(camera_file)
        if image_shape and camera.image_size != (image_shape[1], image_shape[0]):
            raise ValueError(f'{Path(root).name}: calibration is for {camera.image_size}, '
                             f'images are {image_shape[1]}x{image_shape[0]}.')
    else:
        camera = CameraMap.from_lab_setup(setup, image_shape)
        warnings.append('Camera: Lab similarity map only (no lens model, not ruler-checked). '
                        'Redo the 720p calibration before a camera-based fit.')
    segments, skipped = [], []
    for pose in doc['poses']:
        obs = pose['observation']
        role = pose['command'].get('role', 'measurement')
        transient = store.path(pose['path']) / 'transient.json'
        if transient.is_file() and not pose['excluded']:       # a recorded move stands on its own
            segments.append(load_transient(transient, camera, njnt, Path(root).name, pose))
        if obs is None or (pose['excluded'] and not (include_returns and role == 'return')):
            skipped.append(dict(number=pose['number'], reason='excluded' if pose['excluded'] else 'no points'))
            continue
        mode = obs.get('landmark_mode') or 'joints'
        ids = obs.get('landmark_ids')
        if not ids or mode not in ('joints', 'centres'):
            skipped.append(dict(number=pose['number'], reason='silhouette samples, not named landmarks'))
            continue
        names = landmark_names(njnt, mode)
        mm = camera.to_plane_mm(obs['points_px'], names=ids)
        obs_mm = np.full((1, len(names), 2), np.nan)
        mask = np.zeros((1, len(names)), bool)
        for name, xy in zip(ids, mm):
            if name in names:
                obs_mm[0, names.index(name)] = xy
                mask[0, names.index(name)] = True
        segments.append(Segment(
            campaign=Path(root).name, number=pose['number'], label=pose['command'].get('label', ''),
            kind='static', mode=mode, t_in=np.zeros(1), disp_mm=np.asarray(obs['displacement_mm'], float)[None],
            t_obs=np.array([np.inf]), obs_mm=obs_mm, mask=mask, role=role,
            commanded_mm=pose['command'].get('lengths_mm'),
            extra=dict(source=pose.get('reason', ''), stationary_confirmed=obs.get('stationary_confirmed'))))
    if skipped:
        warnings.append(f'{len(skipped)} pose(s) skipped: ' +
                        ', '.join(f"{s['number']} ({s['reason']})" for s in skipped))
    if doc.get('state') != 'complete':
        warnings.append(f"Campaign state is '{doc.get('state')}': {doc.get('reason', '')}")
    meta = dict(state=doc.get('state'), created_utc=doc.get('created_utc'), image_shape=image_shape,
                model_hashes=doc.get('model_hashes'), camera=camera.describe(), skipped=skipped)
    return Campaign(Path(root).name, str(Path(root).resolve()), segments, camera, warnings, meta)


def load_transient(path, camera, njnt, campaign, pose):
    """Schema for the planned Lab transient capture (one file per move)::

        {"mode": "centres"|"joints",
         "motor": [{"t_s": .., "displacement_mm": [d1, d2]}, ...],   # model cable order
         "frames": [{"t_s": .., "landmark_ids": [...], "points_px": [[x, y], ...]}, ...]}

    Times are seconds on the Pi clock, already corrected for the axis read skew.
    """
    doc = json.loads(Path(path).read_text())
    if not doc.get('frames') or not doc.get('motor'):
        raise ValueError(f'{path}: recorded move has no measured frames or no encoder samples.')
    mode = doc.get('mode', 'centres')
    names = landmark_names(njnt, mode)
    motor = sorted(doc['motor'], key=lambda r: r['t_s'])
    t_in = np.array([r['t_s'] for r in motor])
    disp = np.array([r['displacement_mm'] for r in motor], float)
    frames = sorted(doc['frames'], key=lambda r: r['t_s'])
    obs = np.full((len(frames), len(names), 2), np.nan)
    mask = np.zeros((len(frames), len(names)), bool)
    for f, frame in enumerate(frames):
        mm = camera.to_plane_mm(frame['points_px'], names=frame['landmark_ids'])
        for name, xy in zip(frame['landmark_ids'], mm):
            if name in names:
                obs[f, names.index(name)] = xy
                mask[f, names.index(name)] = True
    t0 = t_in[0]
    return Segment(campaign=campaign, number=pose['number'], label=pose['command'].get('label', '') + ' (move)',
                   kind='transient', mode=mode, t_in=t_in - t0, disp_mm=disp,
                   t_obs=np.array([f['t_s'] for f in frames]) - t0, obs_mm=obs, mask=mask,
                   role=pose['command'].get('role', 'measurement'))


def estimate_sigma(segments, tolerance_mm=0.3, default=1.5):
    """Landmark noise [mm] from repeated held poses with the same cable displacement.

    Pooled standard deviation per axis over groups of static segments whose measured
    displacements agree within ``tolerance_mm``. Returns (sigma, n_groups, note).
    """
    static = [s for s in segments if s.kind == 'static']
    groups = []
    for s in static:
        for g in groups:
            if np.max(np.abs(g[0].disp_mm[0] - s.disp_mm[0])) <= tolerance_mm and g[0].mode == s.mode:
                g.append(s)
                break
        else:
            groups.append([s])
    sq, dof = 0., 0
    used = 0
    for g in groups:
        if len(g) < 2:
            continue
        obs = np.stack([s.obs_mm[0] for s in g])          # (n, L, 2)
        mask = np.stack([s.mask[0] for s in g])
        for j in range(obs.shape[1]):
            v = obs[mask[:, j], j]
            if len(v) >= 2:
                sq += float(np.sum((v - v.mean(0)) ** 2)); dof += 2 * (len(v) - 1)
        used += 1
    if dof < 10:
        return default, used, f'default {default} mm (only {dof} degrees of freedom from repeated poses)'
    sigma = float(np.sqrt(sq / dof))
    return sigma, used, f'pooled over {used} repeated-pose groups ({dof} degrees of freedom)'
