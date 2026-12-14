"""Markerless joint measurement from the black TPU strip (the 1 Dec 2026 composite print).

The print has a thin, continuous black TPU strip running down the middle of white PLA
elements. The strip is the bending layer, so its length does not change: on the 16 held
poses of 1 Dec 2026 (D = -70 … +70 mm) it measured 233–236 mm against the model's 235 mm.
Joints are therefore found without markers:

1. the strip is segmented as dark pixels inside the white robot silhouette and thinned
   to a centre line, ordered from its fixed top end (inside the clamp) to the tip;
2. the arc length along it is measured in millimetres (through the lens + plane
   calibration when one is given, otherwise the Lab's px/m scale);
3. j_002 lies START_TO_J002_MM along the strip from its top end (10.2 mm, the median of
   16 manually placed j_002 points; spread ±0.6 mm = click noise), and every further
   joint at the model's rest arc length from j_002.

Against the manual joint points of 1 Dec 2026: median 1.3 px (0.8 mm), 90 % within
2.5 px, worst 4.3 px. The tip is usually just beyond the visible strip and then missing.
Image evidence only: the model supplies only the fixed rest arc lengths between joints.
"""
import json
from pathlib import Path
import numpy as np
import cv2

START_TO_J002_MM = 10.2


def model_arcs_mm(model):
    """Rest arc length [mm] of j_002 … j_N, tip from j_002, and their ids (a SpiRobModel)."""
    tail = np.asarray(model.joint_tail_m)
    return (tail[0] - tail) * 1000., list(model.names[1:]) + ['tip']


def plane_mapper(config, setup):
    """Pixels -> plane mm: the lens + plane calibration if configured, else the Lab scale."""
    path = config.get('camera_calibration')
    if path:
        import sys
        lab = Path(__file__).resolve().parent
        if str(lab) not in sys.path:
            sys.path.insert(0, str(lab))
        from identify.spirob_identify.camera import CameraMap
        cam = CameraMap.from_file(path if Path(path).is_absolute() else lab / path)
        # Each strip point is mapped at its own height (94 -> 86 mm on this print), from its arc length.
        return (lambda px, arc_mm=None: cam.to_plane_mm(px, arc_mm=arc_mm)), f'lens + camera pose {path}'
    ppm = float(setup['pixels_per_m'])
    return (lambda px, arc_mm=None: np.asarray(px, float).reshape(-1, 2) / ppm * 1000.), \
        f'Lab scale {ppm:.1f} px/m (uncalibrated)'


def find_line(rgb, start_hint, white_frac=.73, dark_frac=.38):
    """Ordered centre line [px] of the black strip, from its top end (nearest start_hint) to the tip."""
    from skimage.morphology import skeletonize
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components, shortest_path
    from scipy.spatial import cKDTree
    g = cv2.cvtColor(np.asarray(rgb, np.uint8), cv2.COLOR_RGB2GRAY)
    level = float(np.percentile(g, 99.5))
    white = (g > white_frac * level).astype(np.uint8)
    body = cv2.morphologyEx(white, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    n, lab = cv2.connectedComponents(body)
    hx, hy = np.round(start_hint).astype(int)
    win = lab[max(hy - 40, 0):hy + 40, max(hx - 40, 0):hx + 40]
    ids = [v for v in np.unique(win) if v]
    if not ids:
        raise ValueError('No white robot body near the base; check the camera view and lighting.')
    region = cv2.morphologyEx(np.isin(lab, ids).astype(np.uint8), cv2.MORPH_CLOSE,
                              cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    # dark_frac 0.38: near the tip the strip is ~1 px wide and where it straddles two pixel columns
    # both read ~97 (8 Dec 2026 rest photo); 0.35 broke the line there, 0.42 or bridging the mask
    # made the tightest curls of 1 Dec detour (3.6 px instead of 1.2 px).
    dark = (g < dark_frac * level) & (region > 0)
    ys, xs = np.nonzero(skeletonize(dark))
    if len(xs) < 20:
        raise ValueError('Black centre strip not found inside the robot body.')
    pts = np.c_[xs, ys].astype(float)
    pairs = cKDTree(pts).query_pairs(1.5, output_type='ndarray')
    w = np.linalg.norm(pts[pairs[:, 0]] - pts[pairs[:, 1]], axis=1)
    G = coo_matrix((w, (pairs[:, 0], pairs[:, 1])), shape=(len(pts), len(pts))).tocsr()
    G = G + G.T
    near = int(np.argmin(np.linalg.norm(pts - start_hint, axis=1)))
    if np.linalg.norm(pts[near] - start_hint) > 40:
        raise ValueError('Black strip does not reach the base; is the robot in view?')
    _, comp = connected_components(G, directed=False)
    keep = np.where(comp == comp[near])[0]
    d0 = shortest_path(G, indices=near)
    far = keep[np.argmax(np.where(np.isfinite(d0[keep]), d0[keep], -1))]            # tip end
    d1, pred = shortest_path(G, indices=far, return_predecessors=True)
    # The top end: of the strip points near the base, the one farthest from the tip.
    reach = keep[np.isfinite(d1[keep])]
    base_side = reach[np.linalg.norm(pts[reach] - start_hint, axis=1) < 40]
    start = base_side[np.argmax(d1[base_side])]
    order = [start]
    while order[-1] != far:
        order.append(pred[order[-1]])
    line = pts[order]
    # Thinning eats 1–3 px off each end, differently in each photo (the top end read 162–167 px
    # for the same fixed point). Walk each end outwards along the strip while it stays dark.
    thr = dark_frac * level
    line = np.vstack([_extend(g, line[::-1], thr)[::-1], line[1:-1], _extend(g, line, thr)]) if len(line) > 12 else line
    k = 7
    if len(line) > 2 * k:
        sm = np.c_[np.convolve(line[:, 0], np.ones(k) / k, 'valid'), np.convolve(line[:, 1], np.ones(k) / k, 'valid')]
        line = np.vstack([line[:1], sm, line[-1:]])
    return line


def _extend(g, line, thr, back=6, max_px=8., step=.25):
    """The end of `line` (its last point), pushed outwards along the strip while the image stays
    darker than thr; returns the new end point(s) (1 x 2)."""
    end = line[-1]
    d = end - line[-1 - min(back, len(line) - 1)]
    nrm = np.linalg.norm(d)
    if nrm == 0:
        return end[None]
    d /= nrm
    h, w = g.shape
    t = 0.
    while t < max_px:
        x, y = end + (t + step) * d
        if not (0 <= x < w - 1 and 0 <= y < h - 1):
            break
        x0, y0 = int(x), int(y); fx, fy = x - x0, y - y0
        v = (g[y0, x0] * (1 - fx) * (1 - fy) + g[y0, x0 + 1] * fx * (1 - fy) +
             g[y0 + 1, x0] * (1 - fx) * fy + g[y0 + 1, x0 + 1] * fx * fy)
        if v >= thr:
            break
        t += step
    return (end + t * d)[None]


def measure_centreline(rgb, start_hint, arcs_mm, ids, to_mm, start_to_j002_mm=START_TO_J002_MM, min_joints=10,
                       self_scale=False):
    """Observation in the Lab's format (landmark_mode 'joints'), or ValueError.

    self_scale (uncalibrated camera only): the strip runs from its top end to the tip, a
    fixed START_TO_J002_MM + model length, so each frame's own strip sets the scale
    (the Lab's hand-set px/m was ~1 % off on 1 Dec 2026, 3–8 px at the tip). Applied only
    when the strip is within 5 % of that length, i.e. it was seen to the tip."""
    line = find_line(rgb, np.asarray(start_hint, float))
    # to_mm(px, arc_mm): the height of each strip point depends on its arc length, which in
    # turn comes from the mapped points; two refinements converge (mean height first).
    mm = to_mm(line)
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(mm, axis=0), axis=1))]
    for _ in range(2):
        mm = to_mm(line, arc_mm=s)
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(mm, axis=0), axis=1))]
    full = start_to_j002_mm + float(np.asarray(arcs_mm)[-1])
    scale = 1.
    if self_scale and abs(s[-1] / full - 1) < .05:
        scale = full / s[-1]
        s = s * scale
    target = start_to_j002_mm + np.asarray(arcs_mm, float)
    ok = target <= s[-1]
    if ok.sum() < min_joints:
        raise ValueError(f'Black strip ends after {s[-1]:.0f} mm; only {int(ok.sum())} joints on it.')
    px = np.c_[np.interp(target[ok], s, line[:, 0]), np.interp(target[ok], s, line[:, 1])]
    got = [n for n, o in zip(ids, ok) if o]
    seg = np.linalg.norm(np.diff(px, axis=0), axis=1)
    tails = np.r_[np.cumsum(seg[::-1])[::-1], 0.]
    return dict(points_px=px.tolist(), landmark_ids=got, landmark_mode='joints', tail_distance_px=tails.tolist(),
                curve_px=line.tolist(), visible_arc_px=float(seg.sum()), image_shape=list(np.asarray(rgb).shape[:2]),
                measurement_mode='centreline', measurement_source='black centre strip (automatic)',
                line_start_px=line[0].tolist(), line_length_mm=float(s[-1] / scale), scale_correction=float(scale),
                expected_line_mm=full,
                missing_links=[n for n, o in zip(ids, ok) if not o])


class CentrelineTracker:
    """Per-frame centre-line measurement for a fixed camera and model."""
    profile = {'calibration_id': 'centreline'}

    def __init__(self, model, config, setup):
        self.arcs, self.ids = model_arcs_mm(model)
        self.to_mm, self.scale = plane_mapper(config, setup)
        self.calibrated = bool(config.get('camera_calibration'))
        cl = config.get('centreline') or {}
        self.hint = np.asarray(cl.get('start_px') or [setup['translation_x_px'], setup['translation_y_px']], float)
        self.offset = float(cl.get('start_to_j002_mm', START_TO_J002_MM))

    def update(self, rgb, key=None):
        r = measure_centreline(rgb, self.hint, self.arcs, self.ids, self.to_mm, self.offset,
                               self_scale=not self.calibrated)
        self.hint = np.asarray(r['line_start_px'])      # the strip's top end is fixed in the clamp
        return r


def draw(rgb, result):
    out = np.ascontiguousarray(np.asarray(rgb, np.uint8).copy())
    cv2.polylines(out, [np.round(result['curve_px']).astype(np.int32)], False, (255, 140, 0), 1)
    for (x, y), name in zip(result['points_px'], result['landmark_ids']):
        cv2.circle(out, (round(x), round(y)), 5, (0, 230, 90), 1)
        cv2.putText(out, name[-2:], (round(x) + 7, round(y) + 4), cv2.FONT_HERSHEY_SIMPLEX, .35, (0, 120, 40), 1)
    return out


def measure_campaign_centreline(store, replace=False, progress=None, cancel=None):
    """Held poses of a campaign: centre-line joints; manual points are kept unless replace=True.

    Writes centreline.json and centreline_overlay.jpg per pose and centreline_summary.csv
    (distance to manual joints where they exist). No hardware is used."""
    import csv
    from PIL import Image
    from analysis import Comparator, inputs_at
    from campaign_storage import atomic, encoded
    from spirob_analysis.model import SpiRobModel
    store.verify_model()
    config = store.config()
    engine = Comparator(config, store.doc['fit'])
    tracker = CentrelineTracker(SpiRobModel(config['model']), config, engine.setup())
    rows = []
    for i, pose in enumerate(store.doc['poses']):
        if cancel is not None and cancel.is_set():
            break
        if pose['excluded']:
            continue
        row = dict(pose=pose['number'], label=pose['command'].get('label', ''))
        try:
            item = store.load_item(i)
            packet = item['packet']
            measured = tracker.update(item['rgb'])
            lengths, _ = inputs_at(packet, packet['t_s'], config['live']['max_input_gap_s'])
            obs = engine.observation(measured, lengths, packet)
            obs.update(stationary_confirmed=False)
            folder = store.path(pose['path'])
            atomic(folder / 'centreline.json', encoded(obs))
            Image.fromarray(draw(item['rgb'], measured)).save(folder / 'centreline_overlay.jpg', quality=90)
            row.update(joints=len(obs['landmark_ids']), line_mm=round(obs['line_length_mm'], 1))
            manual = (pose['observation'] or {}).get('joint_points_px') or {}
            if manual:
                e = [float(np.linalg.norm(np.subtract(p, manual[n]))) for n, p in zip(obs['landmark_ids'], obs['points_px'])
                     if n in manual]
                row.update(compared=len(e), median_px=float(np.median(e)), max_px=float(np.max(e)))
            if pose['observation'] is None or replace:
                store.set_observation(i, obs, 'Black centre strip (automatic)')
                row['result'] = 'observation set from centre line'
            else:
                row['result'] = 'manual points kept; centre line saved for comparison'
        except (ValueError, RuntimeError, OSError) as exc:
            row['result'] = 'failed: ' + str(exc)
        rows.append(row)
        if progress:
            progress(i + 1, len(store.doc['poses']), 'Measuring the black centre strip')
    fields = ['pose', 'label', 'joints', 'line_mm', 'compared', 'median_px', 'max_px', 'result']
    with (store.root / 'centreline_summary.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fields); w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in fields})
    return rows
