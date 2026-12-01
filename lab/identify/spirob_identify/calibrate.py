"""Camera calibration at the Lab's image size: lens, then the robot's bending plane.

Three steps, each with its own check:

1. **Lens.** 15–30 photos of a flat checkerboard held at different angles across the
   whole image give the camera matrix K and the distortion (k1, k2, p1, p2, k3).
   Check: reprojection error in pixels.
2. **Plane.** One photo of the board lying flat *at the height of the marker dots*
   (top of the elements) gives a homography from undistorted pixels to board mm.
   A board 2 mm above or below that plane scales every length by about 2 mm / camera
   height above the plane (≈ 1 % at 230 mm).
3. **Robot frame.** Landmarks of the robot at rest (straight, both cables at rest,
   joint points from a Lab campaign pose or a JSON file) are mapped to board mm and
   matched to the model's rest landmarks by a rigid 2D transform (no scale: the board
   is metric). Check: the residual of each landmark in mm.

Optional ruler check: two clicked pixel points on a ruler lying in the same plane and
their true distance.

The result is the JSON read by ``CameraMap.from_file``. Nothing here moves the robot.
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


def plane_homography(corners_px, K, dist, pattern, square_mm):
    """Homography: undistorted pixels -> board mm, and its RMS fit error in mm."""
    und = undistort_px(corners_px, K, dist)
    board = board_points(pattern, square_mm)[:, :2].astype(np.float64)
    H, _ = cv2.findHomography(und, board, 0)
    back = apply_h(H, und)
    return H, float(np.sqrt(np.mean(np.sum((back - board) ** 2, axis=1))))


def apply_h(H, xy):
    h = np.c_[np.asarray(xy, float), np.ones(len(xy))] @ np.asarray(H).T
    return h[:, :2] / h[:, 2:3]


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


def calibrate(board_images, pattern, square_mm, plane_image, rest_px, xml, ruler=None, image_size=None,
              min_views=10, provenance=None):
    sizes, views, used, rejected = set(), [], [], []
    for path in board_images:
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
    K, dist, rms, per = solve_intrinsics(views, pattern, square_mm, size)
    plane = cv2.imread(str(plane_image))
    if plane is None or (plane.shape[1], plane.shape[0]) != size:
        raise ValueError('Plane photo missing or a different size from the board photos.')
    corners = detect_corners(plane, pattern)
    if corners is None:
        raise ValueError('Board not found in the plane photo.')
    H_board, plane_rms = plane_homography(corners, K, dist, pattern, square_mm)
    return finish(K, dist, H_board, rest_px, xml, size, ruler, dict(
        lens=dict(views=len(views), rms_px=rms, per_view_rms_px=per, used=used, rejected=rejected),
        plane=dict(image=str(plane_image), homography_rms_mm=plane_rms), **(provenance or {})))


def finish(K, dist, H_board, rest_px, xml, size, ruler=None, diagnostics=None):
    """Board frame -> model frame from the rest landmarks; assemble the calibration file."""
    model = model_rest_landmarks(xml)
    names = [n for n in rest_px if n in model]
    if len(names) < 3:
        raise ValueError('Need at least three rest landmarks that the model also has (j_002 … tip).')
    board_mm = apply_h(H_board, undistort_px([rest_px[n] for n in names], K, dist))
    model_mm = np.array([model[n] for n in names])
    R, t = rigid_fit(board_mm, model_mm)
    A = np.eye(3); A[:2, :2] = R; A[:2, 2] = t
    H = A @ H_board
    resid = np.linalg.norm(apply_h(H, undistort_px([rest_px[n] for n in names], K, dist)) - model_mm, axis=1)
    out = dict(kind='spirob_camera_calibration', created=dt.datetime.now().isoformat(timespec='seconds'),
               image_size=list(size), K=np.asarray(K).tolist(), dist=np.asarray(dist).tolist(),
               H_plane_mm_from_undistorted_px=H.tolist(),
               frame='Lab model plane: origin link_002, x lateral, y along the neutral backbone [mm]',
               rest_fit=dict(landmarks=names, residual_mm=resid.tolist(), rms_mm=float(np.sqrt(np.mean(resid ** 2))),
                             reflection=bool(np.linalg.det(R) < 0)),
               diagnostics=diagnostics or {})
    if ruler:
        x1, y1, x2, y2, length = ruler
        ends = apply_h(H, undistort_px([[x1, y1], [x2, y2]], K, dist))
        measured = float(np.linalg.norm(ends[1] - ends[0]))
        out['ruler_check'] = dict(true_mm=float(length), measured_mm=measured,
                                  error_percent=100 * (measured - length) / length)
    return out


def summary(cal):
    d = cal.get('diagnostics', {})
    lines = [f"Image size {cal['image_size'][0]}x{cal['image_size'][1]}"]
    if 'lens' in d:
        lines.append(f"Lens: {d['lens']['views']} photos, reprojection RMS {d['lens']['rms_px']:.3f} px"
                     + (f", {len(d['lens']['rejected'])} rejected" if d['lens']['rejected'] else ''))
    if 'plane' in d:
        lines.append(f"Plane homography RMS {d['plane']['homography_rms_mm']:.3f} mm")
    r = cal['rest_fit']
    lines.append(f"Rest landmarks: {len(r['landmarks'])}, RMS {r['rms_mm']:.2f} mm, worst {max(r['residual_mm']):.2f} mm"
                 + (' (mirror image)' if r['reflection'] else ''))
    if 'ruler_check' in cal:
        rc = cal['ruler_check']
        lines.append(f"Ruler: {rc['measured_mm']:.2f} mm for {rc['true_mm']:.2f} mm ({rc['error_percent']:+.2f} %)")
    return '\n'.join(lines)
