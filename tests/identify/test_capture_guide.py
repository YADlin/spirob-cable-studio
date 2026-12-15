"""The guided photo capture, fed rendered camera frames of the rig's geometry, then calibrated."""
import numpy as np
import cv2
import spirob.identify.lab  # noqa: F401  (Lab on sys.path)
from spirob.vision.calibration_capture import TARGETS, CaptureGuide
from spirob.identify.calibrate import calibrate, model_rest_landmarks
from spirob.identify.lab import DEFAULT_XML
from test_calibrate import (CARD, HEIGHTS, H, K, PATTERN, SQUARE, W, board_texture, flat_board_pose, render,
                            rest_photo)

TILTS = {9: (-.5, 0, 0), 10: (.5, 0, 0), 11: (0, .5, 0), 12: (0, -.5, 0), 13: (.3, .3, 0), 14: (.3, -.3, 0),
         15: (-.3, .3, 0), 16: (-.3, -.3, 0), 18: (0, 0, .78), 19: (0, 0, -.78)}


def pose_for(i):
    """Hand-held board pose whose centre lands in the middle of target i."""
    (x0, y0, x1, y1), _ = TARGETS[i]
    u, v = (x0 + x1) / 2 * W, (y0 + y1) / 2 * H
    rvec = np.array(TILTS.get(i, (.05, -.05, .02)), float)
    R, _ = cv2.Rodrigues(rvec)
    z = 300. if i == 17 else 420.
    ray = np.linalg.solve(K, [u, v, 1.]) * z
    centre = np.array([4 * SQUARE, 2.5 * SQUARE, 0.])
    return rvec, ray - R @ centre


def jpeg(img):
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()


def take(guide, frame, t, n=30):
    for _ in range(n):
        t += .1
        _, status, saved = guide.feed(frame, now=t)
        if saved:
            return saved, t, status
    return None, t, status


def test_guided_capture_then_calibrate(tmp_path):
    tex, T = board_texture()
    guide = CaptureGuide(tmp_path / 'photos')
    t = 0.
    for i in range(len(TARGETS)):
        saved, t, status = take(guide, jpeg(render(*pose_for(i), tex, T)), t)
        assert saved and saved.name == f'board_{i + 1:02d}.jpg', (i, status)
    assert guide.step.kind == 'table'
    spots = [(-320., -150., .03), (100., -150., -.02), (-320., 20., .01)]
    first = jpeg(render(*flat_board_pose(*spots[0]), tex, T))
    assert take(guide, first, t, 5)[0] is None                    # not armed: nothing is taken
    for k, spot in enumerate(spots):
        guide.key('table')
        frame = jpeg(render(*flat_board_pose(*spot), tex, T))
        saved, t, status = take(guide, frame, t)
        assert saved and saved.name == f'table_{k + 1}.jpg', (k, status)
    assert guide.step.kind == 'rest'
    img, hint, _ = rest_photo(model_rest_landmarks(DEFAULT_XML))
    guide.line_hint = hint + [4., 3.]
    guide.key('rest')
    t += .1
    assert guide.feed(jpeg(img), now=t)[2] is not None and guide.step.kind == 'done'
    out = tmp_path / 'photos'
    cal = calibrate(sorted(out.glob('board_*.jpg')), PATTERN, SQUARE, sorted(out.glob('table_*.jpg')), None, DEFAULT_XML,
                    strip_heights_mm=HEIGHTS, board_thickness_mm=CARD, image_size=(W, H),
                    rest_image=out / 'rest.jpg', line_hint=guide.line_hint)
    assert cal['diagnostics']['lens']['views'] == 23 and cal['diagnostics']['lens']['rms_px'] < .4
    assert abs(cal['K'][0][0] / K[0, 0] - 1) < .01
    assert cal['rest_fit']['rms_mm'] < .8
    cmd = guide.command()
    assert '--table-images' in cmd and 'table_3.jpg' in cmd and '--rest-image' in cmd and 'board_20.jpg' in cmd
    assert f' {(tmp_path / "photos").resolve()}/board_01.jpg' in cmd and cmd.startswith('cd /')   # full paths


def test_next_moves_on_after_one_breadboard_photo(tmp_path):
    guide = CaptureGuide(tmp_path / 'p')
    guide.step.kind, guide.step.index = 'table', 0
    guide.key('next')
    assert guide.step.kind == 'table'                             # needs at least one photo
    guide.tables = 1
    guide.key('next')
    assert guide.step.kind == 'rest'
