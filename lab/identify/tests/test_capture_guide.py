"""The guided photo capture, fed rendered camera frames, then calibrated end to end."""
import numpy as np
import cv2
import spirob_identify.lab  # noqa: F401  (Lab on sys.path)
from calibration_capture import TARGETS, CaptureGuide
from centreline import START_TO_J002_MM
from spirob_identify.calibrate import calibrate, model_rest_landmarks
from spirob_identify.lab import DEFAULT_XML
from test_calibrate import DIST, H, K, PATTERN, SQUARE, W, board_texture, project, render

TILTS = {9: (-.5, 0, 0), 10: (.5, 0, 0), 11: (0, .5, 0), 12: (0, -.5, 0), 13: (.3, .3, 0), 14: (.3, -.3, 0),
         15: (-.3, .3, 0), 16: (-.3, -.3, 0), 18: (0, 0, .78), 19: (0, 0, -.78)}


def pose_for(i):
    """Board pose whose centre lands in the middle of target i."""
    (x0, y0, x1, y1), _ = TARGETS[i]
    u, v = (x0 + x1) / 2 * W, (y0 + y1) / 2 * H
    rvec = np.array(TILTS.get(i, (.05, -.05, .02)), float)
    R, _ = cv2.Rodrigues(rvec)
    z = 230. if i == 17 else 330.
    ray = np.linalg.solve(K, [u, v, 1.]) * z
    centre = np.array([4 * SQUARE, 2.5 * SQUARE, 0.])
    return rvec, ray - R @ centre


def jpeg(img):
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()


def test_guided_capture_then_calibrate(tmp_path):
    tex, T = board_texture()
    guide = CaptureGuide(tmp_path / 'photos')
    t = 0.
    for i in range(len(TARGETS)):
        frame = jpeg(render(*pose_for(i), tex, T))
        for _ in range(30):
            t += .1
            _, status, saved = guide.feed(frame, now=t)
            if saved:
                break
        assert saved and saved.name == f'board_{i + 1:02d}.jpg', (i, status)
    assert guide.step.kind == 'plane'
    plane_r, plane_t = np.array([0., 0., .05]), np.array([-60., -40., 230.])
    plane = jpeg(render(plane_r, plane_t, tex, T))
    for _ in range(5):                                  # not armed: nothing is taken
        t += .1; assert guide.feed(plane, now=t)[2] is None
    guide.key('plane')
    for _ in range(20):
        t += .1
        if guide.feed(plane, now=t)[2]:
            break
    assert guide.step.kind == 'rest'
    # Robot at rest in that plane, with its black strip.
    model = model_rest_landmarks(DEFAULT_XML)
    Rm = np.array([[0., -1.], [1., 0.]]); tm = np.array([40., 40.])
    xy = np.array([(np.asarray(v) - tm) @ Rm for v in model.values()])
    u = (xy[1] - xy[0]) / np.linalg.norm(xy[1] - xy[0])
    start = xy[0] - u * START_TO_J002_MM
    dense = np.vstack([np.linspace(a, b, 40, endpoint=False) for a, b in zip(np.vstack([start, xy[:-1]]), xy)] + [xy[-1:]])
    img = np.full((H, W, 3), 125, np.uint8)
    cv2.polylines(img, [np.round(project(np.vstack([start - u * 15, dense]), plane_r, plane_t)).astype(np.int32)],
                  False, (235, 235, 235), 34)
    cv2.polylines(img, [np.round(project(dense, plane_r, plane_t) * 8).astype(np.int32)], False, (12, 12, 12), 2,
                  cv2.LINE_AA, shift=3)
    hint = project(np.array([start]), plane_r, plane_t)[0]
    guide.line_hint = hint + [4., 3.]
    guide.key('rest')
    t += .1
    assert guide.feed(jpeg(img), now=t)[2] is not None and guide.step.kind == 'done'
    out = tmp_path / 'photos'
    cal = calibrate(sorted(out.glob('board_*.jpg')), PATTERN, SQUARE, out / 'plane.jpg', None, DEFAULT_XML,
                    image_size=(W, H), rest_image=out / 'rest.jpg', line_hint=guide.line_hint)
    assert cal['diagnostics']['lens']['views'] == 20 and cal['diagnostics']['lens']['rms_px'] < .4
    assert abs(cal['K'][0][0] / K[0, 0] - 1) < .01
    assert cal['rest_fit']['rms_mm'] < .5
    assert '--rest-image' in guide.command() and 'board_20.jpg' in guide.command()
