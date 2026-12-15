"""Guided camera-calibration photos at the Lab's image size (1280x720 on the Pi). Camera only.

Run on the workstation with the Lab closed (the camera has one owner):

    .venv/bin/python calibration_capture.py --out calibration/photos_<date>

It starts the Pi camera through the Lab's camera-only setup session (no motor run,
no torque), shows the live view and guides three steps:

1. Board photos (20 targets). A box shows where the board's centre should be and how to
   tilt it. Any height is fine: hand-held, above the actuators, closer or farther. The
   photo is taken by itself when the whole board is found, its centre is inside the box
   and it has been still for ~1 s. S skips a target you cannot reach.
2. Breadboard photos (up to 3). The board lies flat ON the breadboard in any free area,
   fully in view. Press P; it is taken when still. Move it to another free spot and press
   P again; after 3 it moves on (N moves on after 1 or 2). These fix where the camera is
   relative to the breadboard; the strip's measured heights do the rest.
3. Rest photo. Board away, robot straight with both cables at rest. The black centre
   strip is checked live; press R.

Photos are the camera's own JPEGs, saved unchanged. At the end it prints the
`spirob_identify calibrate` command.
"""
from spirob.paths import RIG_LOCAL
import argparse
import base64
import json
import time
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import cv2

PATTERN = (9, 6)

# Board targets: (x0, y0, x1, y1) as fractions of the image, and what to do.
TARGETS = [
    ((.0, .0, .4, .45), 'Top-left corner, facing the camera, any height'),
    ((.3, .0, .7, .45), 'Top centre, facing the camera, any height (above the actuators is fine; S skips)'),
    ((.6, .0, 1., .45), 'Top-right corner, facing the camera, any height'),
    ((.0, .3, .4, .7), 'Left middle, facing the camera'),
    ((.3, .3, .7, .7), 'Centre, facing the camera'),
    ((.6, .3, 1., .7), 'Right middle, facing the camera'),
    ((.0, .55, .4, 1.), 'Bottom-left corner, facing the camera'),
    ((.3, .55, .7, 1.), 'Bottom centre, facing the camera'),
    ((.6, .55, 1., 1.), 'Bottom-right corner, facing the camera'),
    ((.3, .3, .7, .7), 'Centre, top edge tilted AWAY from the camera (~30°)'),
    ((.3, .3, .7, .7), 'Centre, top edge tilted TOWARDS the camera (~30°)'),
    ((.3, .3, .7, .7), 'Centre, left edge tilted away (~30°)'),
    ((.3, .3, .7, .7), 'Centre, right edge tilted away (~30°)'),
    ((.0, .0, .45, .5), 'Top-left, tilted ~25° (any direction)'),
    ((.55, .0, 1., .5), 'Top-right, tilted ~25° (any direction)'),
    ((.0, .5, .45, 1.), 'Bottom-left, tilted ~25° (any direction)'),
    ((.55, .5, 1., 1.), 'Bottom-right, tilted ~25° (any direction)'),
    ((.25, .25, .75, .75), 'Centre, board closer to the camera (fills more of the view)'),
    ((.0, .25, .5, .75), 'Left half, rotated ~45° in the image plane'),
    ((.5, .25, 1., .75), 'Right half, rotated ~45° in the image plane'),
]


@dataclass
class Step:
    kind: str          # board | table | rest | done
    index: int = 0


class CaptureGuide:
    """Camera-free logic: feed JPEG frames, get an annotated view and saved photos."""

    def __init__(self, out, still_s=1., still_px=1.5, line_hint=None):
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.step = Step('board')
        self.still_s, self.still_px = still_s, still_px
        self.history = []          # (t, corners) of recent detections
        self.saved = []            # corner sets already captured (to avoid duplicates)
        self.armed = False         # table/rest: armed by the P/R key
        self.tables = 0            # breadboard photos taken
        self.line_hint = line_hint
        self.message = ''

    # ------------------------------------------------------------------ keys
    def key(self, k):
        if k == 'skip' and self.step.kind == 'board':
            self._next_board()
        elif k == 'back' and self.step.kind == 'board' and self.step.index > 0:
            self.step.index -= 1
        elif k == 'table' and self.step.kind == 'table':
            self.armed = True
        elif k == 'next' and self.step.kind == 'table' and self.tables >= 1:
            self.step = Step('rest')
        elif k == 'rest' and self.step.kind == 'rest':
            self.armed = True

    def _next_board(self):
        self.step.index += 1
        self.history.clear()
        if self.step.index >= len(TARGETS):
            self.step = Step('table')

    # ---------------------------------------------------------------- frames
    def feed(self, jpeg, now=None):
        """Returns (annotated RGB, status text, saved path or None)."""
        now = time.monotonic() if now is None else now
        rgb = cv2.cvtColor(cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
        view = rgb.copy()
        h, w = rgb.shape[:2]
        saved = None
        if self.step.kind in ('board', 'table'):
            corners = self._detect(rgb)
            if corners is not None:
                cv2.drawChessboardCorners(view, PATTERN, corners.reshape(-1, 1, 2).astype(np.float32), True)
                self.history = [(t, c) for t, c in self.history if now - t <= self.still_s + .5] + [(now, corners)]
            else:
                self.history.clear()
            still = self._still(now)
            if self.step.kind == 'board':
                (x0, y0, x1, y1), text = TARGETS[self.step.index]
                box = (int(x0 * w), int(y0 * h), int(x1 * w), int(y1 * h))
                inside = corners is not None and box[0] <= corners[:, 0].mean() <= box[2] and box[1] <= corners[:, 1].mean() <= box[3]
                cv2.rectangle(view, box[:2], box[2:], (0, 220, 0) if inside else (255, 170, 0), 3)
                status = f'Board photo {self.step.index + 1}/{len(TARGETS)}: {text}.'
                if corners is None:
                    status += '  Board not found: show all of it, avoid glare.'
                elif not inside:
                    status += '  Move the board centre into the box.'
                elif not still:
                    status += '  Hold still…'
                elif self._duplicate(corners):
                    status += '  Too similar to an earlier photo: change angle or position.'
                else:
                    saved = self._save(jpeg, f'board_{self.step.index + 1:02d}.jpg')
                    self.saved.append(corners)
                    self._next_board()
            else:
                status = (f'Breadboard photo {self.tables + 1}/3: lay the board FLAT ON THE BREADBOARD in a free area '
                          '(not on the robot or the actuators), fully in view, and press P.'
                          + (' Use a different spot from the last one. N moves on now.' if self.tables else ''))
                if self.armed and corners is not None and still:
                    if self.saved and self.tables and self._duplicate(corners):
                        status += '  Same spot as the last photo: move the board.'
                    else:
                        self.tables += 1
                        saved = self._save(jpeg, f'table_{self.tables}.jpg')
                        self.saved.append(corners)
                        self.armed = False
                        if self.tables >= 3:
                            self.step = Step('rest')
                elif self.armed:
                    status += '  Armed: waiting for the whole board, still.'
        elif self.step.kind == 'rest':
            status = ('Rest photo: remove the board. Robot straight, both cables at rest, nothing over it. '
                      'Press R when the orange line follows the whole black strip.')
            ok = self._line(rgb, view)
            if self.armed and ok:
                saved = self._save(jpeg, 'rest.jpg')
                self.step = Step('done')
            elif self.armed:
                status += '  Armed: the strip is not found to the tip yet.'
                self.armed = False
        else:
            status = 'Done. Close this window.'
        self.message = status
        return view, status, saved

    def _detect(self, rgb):
        g = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        small = cv2.resize(g, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
        ok, c = cv2.findChessboardCorners(small, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE |
                                          cv2.CALIB_CB_FAST_CHECK)
        if not ok:
            return None
        c = cv2.cornerSubPix(g, (c * 2).astype(np.float32), (5, 5), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-2))
        return c.reshape(-1, 2)

    def _still(self, now):
        recent = [c for t, c in self.history if now - t <= self.still_s]
        if len(recent) < 3 or now - self.history[0][0] < self.still_s:
            return False
        return max(np.max(np.linalg.norm(c - recent[-1], axis=1)) for c in recent) <= self.still_px

    @staticmethod
    def _describe(c):
        """Board placement and attitude: centre, size, in-plane angle, aspect and perspective ratios."""
        g = c.reshape(PATTERN[1], PATTERN[0], 2)
        top, bottom = np.linalg.norm(g[0, -1] - g[0, 0]), np.linalg.norm(g[-1, -1] - g[-1, 0])
        left, right = np.linalg.norm(g[-1, 0] - g[0, 0]), np.linalg.norm(g[-1, -1] - g[0, -1])
        angle = np.degrees(np.arctan2(*(g[0, -1] - g[0, 0])[::-1]))
        return np.array([*c.mean(0), np.sqrt(top * left), angle, (left + right) / (top + bottom), top / bottom, left / right])

    def _duplicate(self, corners):
        """Same place, size, angle and tilt as an earlier photo (a tilt changes the edge ratios)."""
        a = self._describe(corners)
        for c in self.saved:
            b = self._describe(c)
            if (np.linalg.norm(a[:2] - b[:2]) < 40 and abs(a[2] / b[2] - 1) < .1 and abs(a[3] - b[3]) < 8
                    and abs(a[4] / b[4] - 1) < .06 and abs(a[5] - b[5]) < .05 and abs(a[6] - b[6]) < .05):
                return True
        return False

    def _line(self, rgb, view):
        try:
            from spirob.vision.centreline import find_line
            hint = self.line_hint
            line = find_line(rgb, np.asarray(hint, float))
            cv2.polylines(view, [np.round(line).astype(np.int32)], False, (255, 140, 0), 2)
            return len(line) > 100
        except Exception as exc:
            cv2.putText(view, 'Strip: ' + str(exc)[:70], (20, 40), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 60, 60), 2)
            return False

    def _save(self, jpeg, name):
        path = self.out / name
        path.write_bytes(jpeg)
        return path

    def command(self):
        """The calibrate command with full paths, so it runs from any folder."""
        lab = Path(__file__).resolve().parent
        out = self.out.resolve()
        boards = ' '.join(str(p) for p in sorted(out.glob('board_*.jpg')))
        tables = ' '.join(str(p) for p in sorted(out.glob('table_*.jpg')))
        return (f'cd {lab / "identify"} && uv run spirob-fit calibrate '
                f'--board-images {boards} --pattern {PATTERN[0]}x{PATTERN[1]} --square-mm 25 '
                f'--table-images {tables} --board-thickness-mm <card thickness> --strip-height-mm 94,86 '
                f'--camera-height-mm 515 --rest-image {out / "rest.jpg"} '
                f'--out {lab.parent / "rig" / "calibration" / "camera_720p.json"}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True, help='folder for the photos (new or empty)')
    ap.add_argument('--rig', default=str(RIG_LOCAL))
    args = ap.parse_args()
    from PySide6.QtCore import Qt, QTimer
    from PySide6.QtGui import QImage, QPixmap, QKeySequence, QShortcut
    from PySide6.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget
    from spirob.pi.connection import CameraSetupSession, camera_get
    rig = json.loads(Path(args.rig).read_text())
    from spirob.rig import setup as rig_setup
    setup = rig_setup()['camera']['image_to_model']
    hint = [setup.get('translation_x_px', 640), setup.get('translation_y_px', 160)]
    guide = CaptureGuide(args.out, line_hint=hint)
    app = QApplication([])
    win = QWidget(); win.setWindowTitle('SpiRob camera calibration photos (camera only, no motors)')
    lay = QVBoxLayout(win)
    text = QLabel('Starting the camera on the Pi… (up to a minute)'); text.setWordWrap(True)
    text.setStyleSheet('font-size: 16px; padding: 6px')
    image = QLabel(); image.setAlignment(Qt.AlignCenter); image.setMinimumSize(960, 540)
    keys = QLabel('Keys: S skip target · B back · P breadboard photo · N next step · R rest photo · Q quit')
    lay.addWidget(text); lay.addWidget(image, 1); lay.addWidget(keys)
    for k, name in (('S', 'skip'), ('B', 'back'), ('P', 'table'), ('N', 'next'), ('R', 'rest')):
        QShortcut(QKeySequence(k), win, activated=lambda n=name: guide.key(n))
    session = CameraSetupSession(rig)
    QShortcut(QKeySequence('Q'), win, activated=win.close)
    win.resize(1300, 860); win.show(); app.processEvents()
    session.connect()
    last = [None]

    def tick():
        session.last_ui = time.monotonic()
        try:
            packet = camera_get(session.url, session.token, '/packet', timeout=1)
        except Exception as exc:
            text.setText('Camera: ' + str(exc)); return
        if 'image_b64' not in packet or packet.get('frame_index') == last[0]:
            return
        last[0] = packet.get('frame_index')
        view, status, saved = guide.feed(base64.b64decode(packet['image_b64']))
        if saved:
            print('saved', saved, flush=True)
        text.setText(status + (f'\nSaved {saved.name}' if saved else ''))
        h, w = view.shape[:2]
        qimg = QImage(np.ascontiguousarray(view).data, w, h, 3 * w, QImage.Format_RGB888)
        image.setPixmap(QPixmap.fromImage(qimg).scaled(image.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
        if guide.step.kind == 'done' and not done[0]:
            done[0] = True
            print('\nAll photos taken. Next:\n' + guide.command(), flush=True)

    done = [False]
    timer = QTimer(); timer.timeout.connect(tick); timer.start(66)
    try:
        app.exec()
    finally:
        timer.stop()
        session.disconnect()
        print('Camera stopped.')


if __name__ == '__main__':
    main()
