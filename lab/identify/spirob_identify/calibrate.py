"""Camera calibration at the Lab's image size: lens, camera pose, then the robot frame.

Four steps, each with its own check:

1. **Lens.** 15–30 photos of the printed checkerboard, hand-held at any height and angle,
   covering the whole image, give the camera matrix K and distortion (k1, k2, p1, p2, k3).
   Check: reprojection error [px].
2. **Camera pose.** One to three photos of the board lying flat on the breadboard, in any
   free area, give the breadboard plane relative to the camera (normal n, distance D).
   No board needs to be held at the robot's height. Checks: the camera height above the
   breadboard against your tape measure, and how well the photos agree (deg, mm).
3. **Strip heights.** The visible black strip is not level: its top is 94 mm above the
   breadboard at the base and 86 mm at the tip on this print (measured 8 Dec 2026). Each
   point is mapped at its own height h(s), linear in arc length s from the strip's top end.
4. **Robot frame.** The robot straight at rest: the strip gives the joints (or a Lab
   campaign pose / JSON gives them), they are mapped to the breadboard frame at their
   heights and matched to the model's rest landmarks by a rigid 2D transform (no scale).
   Check: residual of each landmark [mm] and the strip length against the model.

Optional ruler check: two pixel points on a ruler lying on the breadboard (or at a given
height) and their true distance. The result is read by ``CameraMap.from_file``. Nothing
here moves the robot.
"""
import datetime as dt
import json
from pathlib import Path
import numpy as np
import cv2


def board_points(pattern, square_mm):
    cols, rows = pattern
    grid = np.zeros((rows * cols, 3), np.float32)
    grid[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_mm
    return grid


def detect_corners(image, pattern):
    """Sub-pixel inner corners of a cols x rows checkerboard, or None."""
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-3))
    return corners.reshape(-1, 2)


def solve_intrinsics(image_points, pattern, square_mm, image_size):
    """K, distortion and per-view RMS reprojection error from detected corners."""
    obj = board_points(pattern, square_mm)
    objs = [obj] * len(image_points)
    imgs = [np.asarray(p, np.float32).reshape(-1, 1, 2) for p in image_points]
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objs, imgs, tuple(image_size), None, None)
    per = []
    for o, i, r, t in zip(objs, imgs, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, dist)
        per.append(float(np.sqrt(np.mean(np.sum((proj - i) ** 2, axis=2)))))
    return K, dist.ravel()[:5], float(rms), per


def undistort_px(points, K, dist):
    """Undistorted pixels; the same converged inverse that CameraMap uses when reading
    the file (OpenCV's default stops after 5 iterations, ~0.2 px off near the corners)."""
    from .camera import undistort
    return undistort(np.asarray(points, np.float64).reshape(-1, 2), np.asarray(K, float), np.asarray(dist, float))


def rigid_fit(src, dst):
    """Rotation (or reflection) R and shift t with dst ≈ src @ R.T + t; least squares."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    a, b = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((src - a).T @ (dst - b))
    R = (U @ Vt).T
    return R, b - a @ R.T


def rest_points_from_campaign(root, pose_number=None, tolerance_mm=.5):
    """Joint landmarks of a held pose with both cables at rest, from a Lab campaign."""
    doc = json.loads((Path(root) / 'campaign.json').read_text())
    for pose in doc['poses']:
        obs = pose.get('observation')
        if not obs or obs.get('landmark_mode') != 'joints':
            continue
        if pose_number is not None and pose['number'] != pose_number:
            continue
        if max(abs(v) for v in obs['displacement_mm']) <= tolerance_mm:
            return dict(zip(obs['landmark_ids'], obs['points_px'])), pose['number'], obs.get('image_shape')
    raise ValueError('No pose with manual joint points and both cables at rest (|displacement| ≤ '
                     f'{tolerance_mm} mm) in {root}' + (f' (pose {pose_number})' if pose_number else '') + '.')


def model_rest_landmarks(xml):
    """Model landmarks j_002..j_N, tip at the straight rest pose, in plane mm."""
    import mujoco
    from .sim import Plane
    m = mujoco.MjModel.from_xml_path(str(xml))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    plane = Plane(m)
    names = [m.joint(i).name for i in range(1, m.njnt)] + ['tip']
    xyz = np.vstack([d.xanchor[1:], d.site_xpos[plane.tip]])
    return dict(zip(names, plane.project_mm(xyz)))


def table_pose(table_images, K, dist, pattern, square_mm, board_thickness_mm=0.):
    """Breadboard plane in the camera frame from photos of the board lying flat on it."""
    obj = board_points(pattern, square_mm).astype(np.float64)
    normals, dists, x_axes, used = [], [], [], []
    for path in table_images:
        img = cv2.imread(str(path))
        c = None if img is None else detect_corners(img, pattern)
        if c is None:
            raise ValueError(f'Board not found in the breadboard photo {path}.')
        ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(-1, 1, 2).astype(np.float64), K, np.asarray(dist, float))
        R, _ = cv2.Rodrigues(rvec)
        n, D = R[:, 2], float(R[:, 2] @ tvec.ravel())
        if D < 0:
            n, D = -n, -D
        normals.append(n); dists.append(D + board_thickness_mm); x_axes.append(R[:, 0]); used.append(str(path))
    n = np.mean(normals, axis=0); n /= np.linalg.norm(n)
    D = float(np.mean(dists))
    e1 = x_axes[0] - (x_axes[0] @ n) * n; e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    spread_deg = [float(np.degrees(np.arccos(np.clip(m @ n, -1, 1)))) for m in normals]
    return dict(normal=n.tolist(), distance_mm=D, origin_mm=(D * n).tolist(), axes=[e1.tolist(), e2.tolist()],
                camera_tilt_deg=float(np.degrees(np.arccos(abs(n[2])))),
                photos=used, per_photo_distance_mm=dists, per_photo_tilt_from_mean_deg=spread_deg,
                board_thickness_mm=board_thickness_mm)


def strip_model(xml, start_height_mm, tip_height_mm, start_to_j002_mm=None):
    """Arc lengths of the landmarks from the strip's top end, and the strip's heights."""
    from .lab import LAB  # noqa: F401  (Lab on sys.path)
    from centreline import START_TO_J002_MM
    offset = START_TO_J002_MM if start_to_j002_mm is None else start_to_j002_mm
    model = model_rest_landmarks(xml)
    ids = list(model)
    xy = np.array([model[n] for n in ids])
    arcs = offset + np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    return dict(start_height_mm=float(start_height_mm), tip_height_mm=float(tip_height_mm),
                length_mm=float(arcs[-1]), start_to_j002_mm=float(offset),
                arc_mm={n: float(a) for n, a in zip(ids, arcs)},
                meaning='Height of the visible strip top above the breadboard, linear in arc length '
                        'from its top end (in the clamp) to the tip.')


def base_frame(cam, table_xy, names, n_base=4):
    """Breadboard (x, y) -> model frame from the clamped base: origin at j_002, backbone
    direction through j_002 … j_005, lateral side fixed so that model → image keeps the
    handedness of the Lab's overlay (model +x right, +y down for an unrotated view), which
    is what the Lab's cable mapping was set against."""
    from .camera import project_table
    q = np.asarray(table_xy, float)[:n_base]
    origin = q[0]
    c = q - q.mean(0)
    y = np.linalg.svd(c)[2][0]
    if (q[-1] - q[0]) @ y < 0:
        y = -y
    x = np.array([y[1], -y[0]])
    h = cam.strip_height(cam.arc_of(names[0]))
    o_px, x_px, y_px = project_table(cam, [origin, origin + 10 * x, origin + 10 * y], h)
    if np.linalg.det(np.c_[x_px - o_px, y_px - o_px]) < 0:
        x = -x
    return np.array([[x[0], x[1], -x @ origin], [y[0], y[1], -y @ origin]])


def rest_points_from_image(rest_image, cam, xml, line_hint):
    """Rest joints from the black TPU strip, arc length in true mm at the strip's heights."""
    from .lab import LAB  # noqa: F401  (Lab on sys.path)
    from centreline import measure_centreline
    rgb = cv2.cvtColor(cv2.imread(str(rest_image)), cv2.COLOR_BGR2RGB)
    strip = cam.params['strip']
    ids = list(strip['arc_mm'])
    arcs = np.array([strip['arc_mm'][n] for n in ids]) - strip['start_to_j002_mm']
    to_mm = lambda px, arc_mm=None: cam.to_plane_mm(px, arc_mm=arc_mm)
    r = measure_centreline(rgb, np.asarray(line_hint, float), arcs, ids, to_mm, strip['start_to_j002_mm'])
    return dict(zip(r['landmark_ids'], r['points_px'])), dict(
        start_px=r['line_start_px'], line_length_mm=r['line_length_mm'], expected_line_mm=r['expected_line_mm'],
        joints=len(r['landmark_ids']))


def calibrate(board_images, pattern, square_mm, table_images, rest_px, xml, strip_heights_mm=(94., 86.),
              board_thickness_mm=0., ruler=None, image_size=None, min_views=10, provenance=None,
              rest_image=None, line_hint=None, camera_height_mm=None, strip_scale=True, max_shift_mm=10.):
    from .camera import CameraMap
    sizes, views, used, rejected = set(), [], [], []
    for path in list(board_images) + list(table_images):
        img = cv2.imread(str(path))
        if img is None:
            rejected.append((str(path), 'unreadable')); continue
        sizes.add((img.shape[1], img.shape[0]))
        c = detect_corners(img, pattern)
        if c is None:
            rejected.append((str(path), 'board not found')); continue
        views.append(c); used.append(str(path))
    if len(sizes) != 1:
        raise ValueError(f'All photos must have one size; found {sorted(sizes)}.')
    size = sizes.pop()
    if image_size and tuple(image_size) != size:
        raise ValueError(f'Photos are {size[0]}x{size[1]}, expected {image_size[0]}x{image_size[1]}.')
    if len(views) < min_views:
        raise ValueError(f'Board found in {len(views)} photos; need at least {min_views}.')
    if not table_images:
        raise ValueError('Give at least one photo of the board lying flat on the breadboard.')
    K, dist, rms, per = solve_intrinsics(views, pattern, square_mm, size)
    table = table_pose(table_images, K, dist, pattern, square_mm, board_thickness_mm)
    doc = dict(kind='spirob_camera_calibration', version=2, created=dt.datetime.now().isoformat(timespec='seconds'),
               image_size=list(size), K=np.asarray(K).tolist(), dist=np.asarray(dist).tolist(), table=table,
               strip=strip_model(xml, *strip_heights_mm),
               frame='Lab model plane: origin j_002 at rest, x lateral, y along the neutral backbone [mm]')
    cam = CameraMap.from_dict(doc)                          # breadboard frame, not yet the model frame
    line = None
    if rest_image is not None:
        rest_px, line = rest_points_from_image(rest_image, cam, xml, line_hint)
        if strip_scale:
            # The strip is a ruler of known length (245.2 mm, inextensible) lying at exactly the
            # heights that matter. Shift the breadboard plane along its normal until the rest strip
            # measures that length; this absorbs small errors in card thickness and strip heights
            # (8 Dec 2026: the breadboard holes could not serve: they are deep, and the dark blob
            # seen is their interior, several mm below the surface).
            n = np.asarray(table['normal']); hbar = .5 * sum(strip_heights_mm); shift = 0.
            for _ in range(4):
                step = (line['expected_line_mm'] / line['line_length_mm'] - 1) * (table['distance_mm'] - hbar)
                shift += step; table['distance_mm'] += step; table['origin_mm'] = (table['distance_mm'] * n).tolist()
                cam = CameraMap.from_dict(doc)
                rest_px, line = rest_points_from_image(rest_image, cam, xml, line_hint)
                if abs(step) < .01:
                    break
            table['strip_length_shift_mm'] = float(shift)
            if abs(shift) > max_shift_mm:
                raise ValueError(f'The rest strip needs the breadboard plane moved by {shift:+.1f} mm to measure its '
                                 f'true length; more than {max_shift_mm:g} mm means a measured height, the card '
                                 'thickness or the rest photo is wrong. Check them, or pass --no-strip-scale.')
    model = model_rest_landmarks(xml)
    names = [n for n in rest_px if n in model]
    if len(names) < 4 or names[:4] != list(model)[:4]:
        raise ValueError('Need the first four rest joints (j_002 … j_005) to set the robot frame.')
    pts = [rest_px[n] for n in names]
    board_mm = cam.to_plane_mm(pts, names=names)
    doc['to_model'] = base_frame(cam, board_mm, names).tolist()
    cam = CameraMap.from_dict(doc)
    measured = cam.to_plane_mm(pts, names=names)
    model_mm = np.array([model[n] for n in names])
    resid = np.linalg.norm(measured - model_mm, axis=1)
    # A soft body need not rest perfectly straight: this is the rest pose's shape against the
    # straight model, not a calibration error (the frame comes from the clamped base only).
    doc['rest_fit'] = dict(landmarks=names, residual_mm=resid.tolist(), rms_mm=float(np.sqrt(np.mean(resid ** 2))),
                           lateral_mm=(measured[:, 0] - model_mm[:, 0]).tolist(),
                           along_mm=(measured[:, 1] - model_mm[:, 1]).tolist(), reflection=False,
                           frame='origin j_002; backbone direction through j_002 … j_005; '
                                 'lateral side as in the Lab overlay (model→image keeps its handedness)')
    if line:
        # The Lab's centreline.py reads start_px; the length is a check of the whole chain.
        doc['centreline'] = dict(line, rest_image=str(rest_image))
    if ruler:
        x1, y1, x2, y2, length, *h = ruler
        ends = cam.table_xy([[x1, y1], [x2, y2]], h[0] if h else 0.)
        measured = float(np.linalg.norm(ends[1] - ends[0]))
        doc['ruler_check'] = dict(true_mm=float(length), measured_mm=measured, height_mm=float(h[0] if h else 0.),
                                  error_percent=100 * (measured - length) / length)
    doc['diagnostics'] = dict(lens=dict(views=len(views), rms_px=rms, per_view_rms_px=per, used=used,
                                        rejected=rejected),
                              camera_height_measured_mm=camera_height_mm, **(provenance or {}))
    return doc


def summary(cal):
    d = cal.get('diagnostics', {})
    t = cal['table']
    lines = [f"Image size {cal['image_size'][0]}x{cal['image_size'][1]}"]
    if 'lens' in d:
        lines.append(f"Lens: {d['lens']['views']} photos, reprojection RMS {d['lens']['rms_px']:.3f} px"
                     + (f", {len(d['lens']['rejected'])} rejected" if d['lens']['rejected'] else ''))
    check = d.get('camera_height_measured_mm')
    if t.get('strip_length_shift_mm') is not None:
        lines.append(f"Breadboard plane moved {t['strip_length_shift_mm']:+.2f} mm so the rest strip measures its "
                     f"true length (absorbs card-thickness and strip-height errors)")
    lines.append(f"Camera {t['distance_mm']:.1f} mm above the breadboard along its normal"
                 + (f" (tape measure {check:g} mm; the lens's optical centre sits inside the housing)" if check else '')
                 + f", tilted {t['camera_tilt_deg']:.2f}° from vertical; {len(t['photos'])} breadboard photos agree "
                   f"within {max(t['per_photo_tilt_from_mean_deg']):.2f}° and "
                   f"{np.ptp(t['per_photo_distance_mm']):.2f} mm")
    s = cal['strip']
    lines.append(f"Strip top {s['start_height_mm']:g} mm (base) -> {s['tip_height_mm']:g} mm (tip) over {s['length_mm']:.1f} mm")
    r = cal['rest_fit']
    lat = np.asarray(r.get('lateral_mm', [0.]))
    lines.append(f"Robot frame from the clamped base (j_002 … j_005). Rest pose vs the straight model: "
                 f"{len(r['landmarks'])} joints, largest sideways bow {lat[np.argmax(np.abs(lat))]:+.2f} mm, "
                 f"tip {r['residual_mm'][-1]:.2f} mm (the body's rest shape, not a calibration error)")
    if 'centreline' in cal:
        c = cal['centreline']
        lines.append(f"Centre strip at rest: {c['line_length_mm']:.1f} mm measured, {c['expected_line_mm']:.1f} mm expected "
                     f"({100 * (c['line_length_mm'] / c['expected_line_mm'] - 1):+.2f} %), starts at "
                     f"({c['start_px'][0]:.0f}, {c['start_px'][1]:.0f}) px")
    if 'ruler_check' in cal:
        rc = cal['ruler_check']
        lines.append(f"Ruler: {rc['measured_mm']:.2f} mm for {rc['true_mm']:.2f} mm ({rc['error_percent']:+.2f} %)")
    return '\n'.join(lines)
