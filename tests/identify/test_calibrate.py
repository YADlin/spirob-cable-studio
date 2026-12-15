"""Calibration on rendered, distorted 1280x720 photos with the rig's geometry and a known truth.

Camera ~515 mm above the breadboard, looking down with a small tilt; the board on 1.5 mm
card lies flat on the breadboard at three free spots; the robot's visible strip top runs
from 94 mm (base) to 86 mm (tip) above the breadboard (NYK, 8 Dec 2026).
"""
import json
import numpy as np
import pytest
import cv2
import spirob.identify.lab  # noqa: F401  (Lab on sys.path)
from spirob.vision.centreline import START_TO_J002_MM
from spirob.identify.calibrate import board_points, calibrate, model_rest_landmarks, summary
from spirob.identify.camera import CameraMap
from spirob.identify.lab import DEFAULT_XML

W, H = 1280, 720
K = np.array([[830., 0, 652.], [0, 826., 355.], [0, 0, 1]])        # ~1.6 px/mm on the breadboard, as on the rig
DIST = np.array([-.22, .07, .0008, -.0006, -.01])
PATTERN, SQUARE = (9, 6), 25.
CARD = 1.5
R_TABLE, _ = cv2.Rodrigues(np.array([.02, -.03, .015]))      # breadboard frame -> camera frame
T_TABLE = np.array([10., -5., 515.])                         # breadboard origin in the camera frame [mm]
HEIGHTS = (94., 86.)


def board_texture(px_per_mm=8, margin=1.5):
    cols, rows = PATTERN[0] + 1, PATTERN[1] + 1
    s = int(SQUARE * px_per_mm); m = int(margin * SQUARE * px_per_mm)
    img = np.full((rows * s + 2 * m, cols * s + 2 * m), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                img[m + r * s:m + (r + 1) * s, m + c * s:m + (c + 1) * s] = 0
    T = np.array([[1 / px_per_mm, 0, -(m + s) / px_per_mm], [0, 1 / px_per_mm, -(m + s) / px_per_mm], [0, 0, 1]])
    return img, T


def render(rvec, tvec, texture, T):
    """Distorted camera image of the board at pose (rvec, tvec) [mm]."""
    R, _ = cv2.Rodrigues(rvec)
    Hb = K @ np.c_[R[:, :2], tvec]
    ideal = cv2.warpPerspective(texture, Hb @ T, (W, H), flags=cv2.INTER_AREA, borderValue=128)
    u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    und = cv2.undistortPoints(np.stack([u, v], -1).reshape(-1, 1, 2), K, DIST, P=K).reshape(H, W, 2)
    return cv2.remap(ideal, und[..., 0], und[..., 1], cv2.INTER_LINEAR, borderValue=128)


def table_to_camera(xyz_table):
    """Breadboard frame (x, y, z down into the table) -> camera frame."""
    return np.asarray(xyz_table, float) @ R_TABLE.T + T_TABLE


def project_table(xy, height):
    """Pixels of breadboard points (x, y) at height(s) above the breadboard."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    h = np.broadcast_to(np.asarray(height, float), (len(xy),))
    cam = table_to_camera(np.c_[xy, -h])
    return cv2.projectPoints(cam, np.zeros(3), np.zeros(3), K, DIST)[0].reshape(-1, 2)


def flat_board_pose(x, y, phi):
    Rz, _ = cv2.Rodrigues(np.array([0., 0., phi]))
    R = R_TABLE @ Rz
    t = T_TABLE + R_TABLE @ np.array([x, y, -CARD])
    return cv2.Rodrigues(R)[0].ravel(), t


# The robot in the breadboard frame: model (x lateral, y along the backbone) -> table (x, y).
RM = np.array([[np.cos(.04), -np.sin(.04)], [np.sin(.04), np.cos(.04)]])
TM = np.array([30., -140.])


def robot_table_xy(model_xy):
    return np.asarray(model_xy, float) @ RM.T + TM


def strip_height(arc_from_start, length):
    return HEIGHTS[0] + (HEIGHTS[1] - HEIGHTS[0]) * np.clip(arc_from_start / length, 0, 1)


def rest_photo(model):
    """The straight robot: white body, black strip from its top end (in the clamp) to the tip."""
    names = list(model)
    xy = np.array([model[n] for n in names])
    u = (xy[1] - xy[0]) / np.linalg.norm(xy[1] - xy[0])
    start = xy[0] - u * START_TO_J002_MM
    pts = np.vstack([start, xy])
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    length = arc[-1]
    # The real strip has square ends; a drawn 3 px line has round caps 1.5 px (~0.9 mm) long: trim them.
    s = np.linspace(.9, length - .9, 600)
    dense = np.c_[np.interp(s, arc, pts[:, 0]), np.interp(s, arc, pts[:, 1])]
    img = np.full((H, W, 3), 125, np.uint8)
    body = project_table(robot_table_xy(np.vstack([start - u * 15, dense])), 92.)
    cv2.polylines(img, [np.round(body).astype(np.int32)], False, (235, 235, 235), 40)
    line = project_table(robot_table_xy(dense), strip_height(s, length))
    cv2.polylines(img, [np.round(line * 8).astype(np.int32)], False, (12, 12, 12), 3, cv2.LINE_AA, shift=3)
    return img, project_table(robot_table_xy([start]), HEIGHTS[0])[0], length


@pytest.fixture(scope='module')
def photos(tmp_path_factory):
    d = tmp_path_factory.mktemp('cal')
    tex, T = board_texture()
    rng = np.random.default_rng(4)
    boards = []
    for i in range(16):                                   # hand-held, any height and tilt
        rvec = np.array([rng.uniform(-.45, .45), rng.uniform(-.45, .45), rng.uniform(-.3, .3)])
        tvec = np.array([rng.uniform(-200, 20), rng.uniform(-110, -20), rng.uniform(330, 470)])
        p = d / f'board_{i:02d}.png'; cv2.imwrite(str(p), render(rvec, tvec, tex, T)); boards.append(p)
    tables = []
    for i, (x, y, phi) in enumerate([(-320., -150., .03), (100., -150., -.02), (-320., 20., .01)]):
        p = d / f'table_{i + 1}.png'; cv2.imwrite(str(p), render(*flat_board_pose(x, y, phi), tex, T)); tables.append(p)
    model = model_rest_landmarks(DEFAULT_XML)
    img, hint, length = rest_photo(model)
    cv2.imwrite(str(d / 'rest.png'), img)
    return d, boards, tables, hint, length


def test_lens_pose_strip_and_robot_frame(photos):
    d, boards, tables, hint, length = photos
    ruler = project_table([[-250., 120.], [-50., 120.]], 0.)
    cal = calibrate(boards, PATTERN, SQUARE, tables, None, DEFAULT_XML, strip_heights_mm=HEIGHTS,
                    board_thickness_mm=CARD, ruler=[*ruler[0], *ruler[1], 200.], image_size=(W, H),
                    rest_image=d / 'rest.png', line_hint=hint + [3., -4.], camera_height_mm=515.)
    print(summary(cal))
    Kc = np.array(cal['K'])
    assert abs(Kc[0, 0] / K[0, 0] - 1) < .01 and abs(Kc[1, 1] / K[1, 1] - 1) < .01
    assert cal['diagnostics']['lens']['rms_px'] < .3
    true_height = float(R_TABLE[:, 2] @ T_TABLE)                 # camera above the breadboard along its normal
    assert abs(cal['table']['distance_mm'] - true_height) < 3
    # Frame from the clamped base (j_002 … j_005) only: a straight robot comes back within ~0.5 mm.
    assert cal['rest_fit']['rms_mm'] < .6 and len(cal['rest_fit']['landmarks']) >= 18
    c = cal['centreline']
    assert abs(c['line_length_mm'] / c['expected_line_mm'] - 1) < .005
    assert abs(cal['ruler_check']['error_percent']) < .2
    (d / 'camera.json').write_text(json.dumps(cal))


def test_bent_pose_needs_the_strip_heights(photos):
    """Joints of a curled pose map back to the model within 0.8 mm with per-point heights (frame
    direction from the base only, ~0.1°, plus ~0.2 % strip-length error); one plane at the mean
    height is at least twice as bad."""
    d, *_ = photos
    cam = CameraMap.from_file(d / 'camera.json')
    strip = cam.params['strip']
    names = list(strip['arc_mm'])
    arcs = np.array([strip['arc_mm'][n] for n in names]) - strip['start_to_j002_mm']
    R = 110.                                                      # curl of radius 110 mm toward +x
    truth = np.c_[R * (1 - np.cos(arcs / R)), R * np.sin(arcs / R)]
    px = project_table(robot_table_xy(truth), strip_height(arcs + strip['start_to_j002_mm'], strip['length_mm']))
    good = np.linalg.norm(cam.to_plane_mm(px, names=names) - truth, axis=1)
    flat = np.linalg.norm(cam.to_plane_mm(px, height_mm=90.) - truth, axis=1)
    print(f'per-point heights: max {good.max():.3f} mm; one plane at 90 mm: max {flat.max():.3f} mm')
    assert good.max() < .8 and flat.max() > 2 * good.max()


def test_wrong_image_size_is_refused(photos):
    d, boards, tables, *_ = photos
    with pytest.raises(ValueError, match='expected 1920x1080'):
        calibrate(boards, PATTERN, SQUARE, tables, {}, DEFAULT_XML, image_size=(1920, 1080))
