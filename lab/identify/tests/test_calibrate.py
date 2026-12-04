"""Calibration on rendered, distorted 1280x720 checkerboard photos with a known truth."""
import json
import numpy as np
import pytest
import cv2
from spirob_identify.calibrate import board_points, calibrate, model_rest_landmarks, summary
from spirob_identify.camera import CameraMap
from spirob_identify.lab import DEFAULT_XML

W, H = 1280, 720
K = np.array([[910., 0, 652.], [0, 905., 355.], [0, 0, 1]])
DIST = np.array([-.28, .09, .0008, -.0006, -.012])
PATTERN, SQUARE = (9, 6), 15.


def board_texture(px_per_mm=8, margin=1.5):
    cols, rows = PATTERN[0] + 1, PATTERN[1] + 1
    s = int(SQUARE * px_per_mm); m = int(margin * SQUARE * px_per_mm)
    img = np.full((rows * s + 2 * m, cols * s + 2 * m), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                img[m + r * s:m + (r + 1) * s, m + c * s:m + (c + 1) * s] = 0
    # texture pixel -> board mm (origin at the first inner corner)
    T = np.array([[1 / px_per_mm, 0, -(m + s) / px_per_mm], [0, 1 / px_per_mm, -(m + s) / px_per_mm], [0, 0, 1]])
    return img, T


def render(rvec, tvec, texture, T):
    """Distorted camera image of the board at pose (rvec, tvec) [mm]."""
    R, _ = cv2.Rodrigues(rvec)
    Hb = K @ np.c_[R[:, :2], tvec]                      # board mm (z=0) -> undistorted px
    ideal = cv2.warpPerspective(texture, Hb @ T, (W, H), flags=cv2.INTER_AREA, borderValue=128)
    u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    und = cv2.undistortPoints(np.stack([u, v], -1).reshape(-1, 1, 2), K, DIST, P=K).reshape(H, W, 2)
    return cv2.remap(ideal, und[..., 0], und[..., 1], cv2.INTER_LINEAR, borderValue=128)


def project(points_mm, rvec, tvec):
    p = np.c_[points_mm, np.zeros(len(points_mm))].astype(np.float64)
    return cv2.projectPoints(p, rvec, tvec, K, DIST)[0].reshape(-1, 2)


@pytest.fixture(scope='module')
def photos(tmp_path_factory):
    d = tmp_path_factory.mktemp('cal')
    tex, T = board_texture()
    rng = np.random.default_rng(4)
    paths = []
    for i in range(16):
        rvec = np.array([rng.uniform(-.45, .45), rng.uniform(-.45, .45), rng.uniform(-.3, .3)])
        tvec = np.array([rng.uniform(-110, 10), rng.uniform(-70, -10), rng.uniform(260, 340)])
        img = render(rvec, tvec, tex, T)
        p = d / f'board_{i:02d}.png'; cv2.imwrite(str(p), img); paths.append(p)
    # Board flat in the robot plane, 230 mm from the camera, slightly rotated.
    plane_r, plane_t = np.array([.0, .0, .05]), np.array([-60., -40., 230.])
    cv2.imwrite(str(d / 'plane.png'), render(plane_r, plane_t, tex, T))
    return d, paths, plane_r, plane_t


def test_lens_plane_and_robot_frame(photos):
    d, paths, plane_r, plane_t = photos
    # The robot at rest in that plane: model frame = board frame rotated 90 deg and shifted.
    model = model_rest_landmarks(DEFAULT_XML)
    Rm = np.array([[0., -1.], [1., 0.]]); tm = np.array([40., 40.])         # model mm = board mm @ Rm.T + tm; robot inside the image
    board_mm = {n: (np.asarray(xy) - tm) @ Rm for n, xy in model.items()}
    rest_px = {n: project(np.array([xy]), plane_r, plane_t)[0].tolist() for n, xy in board_mm.items()}
    ruler_px = project(np.array([[0., 0.], [120., 0.]]), plane_r, plane_t)
    cal = calibrate(paths, PATTERN, SQUARE, d / 'plane.png', rest_px, DEFAULT_XML,
                    ruler=[*ruler_px[0], *ruler_px[1], 120.], image_size=(W, H))
    print(summary(cal))
    Kc = np.array(cal['K'])
    assert abs(Kc[0, 0] / K[0, 0] - 1) < .01 and abs(Kc[1, 1] / K[1, 1] - 1) < .01
    assert abs(Kc[0, 2] - K[0, 2]) < 3 and abs(Kc[1, 2] - K[1, 2]) < 3
    assert cal['diagnostics']['lens']['rms_px'] < .3
    assert cal['rest_fit']['rms_mm'] < .1 and not cal['rest_fit']['reflection']
    assert abs(cal['ruler_check']['error_percent']) < .1
    path = d / 'camera.json'; path.write_text(json.dumps(cal))
    cam = CameraMap.from_file(path)
    names = list(model)
    got = cam.to_plane_mm([rest_px[n] for n in names])
    err = np.linalg.norm(got - np.array([model[n] for n in names]), axis=1)
    # Reading the file reproduces the calibration exactly; the worst point is the tip near the
    # image edge, where the board photos give little coverage and the distortion extrapolates.
    assert np.allclose(err, [cal['rest_fit']['residual_mm'][cal['rest_fit']['landmarks'].index(n)] for n in names],
                       atol=1e-6)
    assert err.max() < .3


def test_wrong_image_size_is_refused(photos):
    d, paths, *_ = photos
    with pytest.raises(ValueError, match='expected 1920x1080'):
        calibrate(paths, PATTERN, SQUARE, d / 'plane.png', {}, DEFAULT_XML, image_size=(1920, 1080))


def test_rest_pose_from_the_black_strip(photos):
    """Rest joints measured on a rendered photo of the straight robot (no clicked points)."""
    import spirob_identify.lab  # noqa: F401  (Lab on sys.path)
    from centreline import START_TO_J002_MM as START_TO_J002_MM_FOR_TEST
    d, paths, plane_r, plane_t = photos
    model = model_rest_landmarks(DEFAULT_XML)
    Rm = np.array([[0., -1.], [1., 0.]]); tm = np.array([40., 40.])
    xy = np.array([(np.asarray(v) - tm) @ Rm for v in model.values()])         # board mm, j_002 … tip
    u = (xy[1] - xy[0]) / np.linalg.norm(xy[1] - xy[0])
    start = xy[0] - u * START_TO_J002_MM_FOR_TEST
    dense = np.vstack([np.linspace(a, b, 40, endpoint=False) for a, b in zip(np.vstack([start, xy[:-1]]), xy)] + [xy[-1:]])
    img = np.full((H, W, 3), 125, np.uint8)
    body = project(np.vstack([start - u * 15, dense]), plane_r, plane_t)
    cv2.polylines(img, [np.round(body).astype(np.int32)], False, (235, 235, 235), 34)
    cv2.polylines(img, [np.round(project(dense, plane_r, plane_t) * 8).astype(np.int32)], False, (12, 12, 12), 2,
                  cv2.LINE_AA, shift=3)
    path = d / 'rest.png'; cv2.imwrite(str(path), img)
    hint = project(np.array([start]), plane_r, plane_t)[0]
    cal = calibrate(paths, PATTERN, SQUARE, d / 'plane.png', None, DEFAULT_XML, image_size=(W, H),
                    rest_image=path, line_hint=hint + [3., -4.])
    print(summary(cal))
    assert cal['rest_fit']['rms_mm'] < .4 and len(cal['rest_fit']['landmarks']) >= 18
    c = cal['centreline']
    assert abs(c['line_length_mm'] / c['expected_line_mm'] - 1) < .01
    assert np.linalg.norm(np.asarray(c['start_px']) - hint) < 3
