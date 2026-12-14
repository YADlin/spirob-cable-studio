"""Image pixels -> millimetres in the robot's bending plane.

Two sources:

* ``CameraMap.from_lab_setup``: the Lab's saved comparison setup (one scale, rotation
  and shift). No lens model, no heights; marked ``calibrated=False``, and ``fit``
  refuses such data unless told otherwise.
* ``CameraMap.from_file``: a lens + camera-pose calibration (spirob_identify calibrate).

How the calibrated map works. The lens model (K, distortion) turns a pixel into a ray
from the camera. The board photographed flat on the breadboard fixes where the
breadboard is relative to the camera: a unit normal n and the distance D along it. A
point the camera sees on the robot lies at a known height h above the breadboard, so its
3D position is where the ray meets the plane n·X = D − h. Its vertical projection onto
the breadboard, rotated and shifted onto the model frame (fitted once from the robot at
rest), gives the model-plane coordinates.

The visible black strip is not one plane: on this print its top is 94 mm above the
breadboard at the base and 86 mm at the tip (measured 8 Dec 2026), linear along the
strip. Each landmark is therefore mapped at its own height h(s), s = arc length from the
strip's top end. With one height for the whole robot, points 130 mm from the camera axis
move by 130 mm · Δh / (camera height − h): about 1.2 mm for Δh = 4 mm, 4 mm for Δh = 14 mm.
The joints sit on vertical hinge axes directly below the strip, so the strip's (x, y) is
the joint's (x, y).
"""
import json
from dataclasses import dataclass, field
from pathlib import Path
import numpy as np


@dataclass
class CameraMap:
    source: str
    calibrated: bool
    image_size: tuple | None
    params: dict = field(default_factory=dict)

    @classmethod
    def from_lab_setup(cls, setup, image_shape=None):
        keys = ('pixels_per_m', 'rotation_rad', 'translation_x_px', 'translation_y_px')
        p = {k: float(setup[k]) for k in keys}
        size = None if image_shape is None else (int(image_shape[1]), int(image_shape[0]))
        return cls('lab_similarity', False, size, p)

    @classmethod
    def from_file(cls, path):
        doc = json.loads(Path(path).read_text())
        if 'table' not in doc:
            raise ValueError(f'{path}: not a camera-pose calibration (re-run spirob_identify calibrate).')
        return cls.from_dict(doc, str(path))

    @classmethod
    def from_dict(cls, doc, name='calibration'):
        t = doc['table']
        p = dict(K=np.asarray(doc['K'], float), dist=np.asarray(doc.get('dist', [0] * 5), float),
                 n=np.asarray(t['normal'], float), D=float(t['distance_mm']), O=np.asarray(t['origin_mm'], float),
                 E=np.asarray(t['axes'], float), A=np.asarray(doc.get('to_model', [[1, 0, 0], [0, 1, 0]]), float),
                 strip=doc.get('strip'), file=name)
        return cls('lens_and_pose', True, tuple(doc['image_size']), p)

    def describe(self):
        p = self.params
        if self.source == 'lab_similarity':
            return (f"Lab similarity map {p['pixels_per_m']:.1f} px/m, rotation {p['rotation_rad']:.5f} rad, "
                    f"origin ({p['translation_x_px']:.1f}, {p['translation_y_px']:.1f}) px; no lens model")
        s = p['strip'] or {}
        return (f"Lens + camera pose from {p['file']} at {self.image_size}; camera {p['D']:.1f} mm above the "
                f"breadboard; strip top {s.get('start_height_mm', '?')}→{s.get('tip_height_mm', '?')} mm")

    # Heights ---------------------------------------------------------------
    def strip_height(self, arc_mm):
        """Height of the visible strip [mm] at arc length from its top end (linear)."""
        s = self.params['strip']
        f = np.clip(np.asarray(arc_mm, float) / s['length_mm'], 0, 1)
        return s['start_height_mm'] + (s['tip_height_mm'] - s['start_height_mm']) * f

    def arc_of(self, name):
        """Arc length from the strip's top end to a landmark: j_NNN, tip or link_NNN (centre)."""
        arcs = self.params['strip']['arc_mm']
        if name in arcs:
            return arcs[name]
        if name.startswith('link_'):
            joints = [k for k in arcs if k.startswith('j_')]
            i = joints.index('j_' + name[5:])
            nxt = joints[i + 1] if i + 1 < len(joints) else 'tip'
            return .5 * (arcs[joints[i]] + arcs[nxt])
        raise KeyError(name)

    # Mapping ---------------------------------------------------------------
    def to_plane_mm(self, px, names=None, arc_mm=None, height_mm=None):
        """Model-plane mm. Heights from landmark names, arc lengths, explicit values, or the strip mean."""
        px = np.asarray(px, float).reshape(-1, 2)
        p = self.params
        if self.source == 'lab_similarity':
            c, s = np.cos(p['rotation_rad']), np.sin(p['rotation_rad'])
            R = np.array([[c, -s], [s, c]])
            t = np.array([p['translation_x_px'], p['translation_y_px']])
            return (px - t) @ R / p['pixels_per_m'] * 1000.
        if height_mm is None:
            if names is not None:
                height_mm = self.strip_height([self.arc_of(n) for n in names])
            elif arc_mm is not None:
                height_mm = self.strip_height(arc_mm)
            else:
                s = p['strip']
                height_mm = .5 * (s['start_height_mm'] + s['tip_height_mm']) if s else 0.
        q = self.table_xy(px, height_mm)
        return q @ p['A'][:, :2].T + p['A'][:, 2]

    def table_xy(self, px, height_mm):
        """Breadboard-frame (x, y) [mm] of the point seen at px, lying at height_mm."""
        p = self.params
        und = undistort(np.asarray(px, float).reshape(-1, 2), p['K'], p['dist'])
        rays = np.c_[und, np.ones(len(und))] @ np.linalg.inv(p['K']).T
        h = np.broadcast_to(np.asarray(height_mm, float), (len(rays),))
        lam = (p['D'] - h) / (rays @ p['n'])
        P = rays * lam[:, None]
        return (P - p['O']) @ p['E'].T


def project_table(cam, xy, height_mm):
    """Pixels of breadboard-frame points (x, y) at height(s) above the breadboard (forward model)."""
    p = cam.params
    xy = np.asarray(xy, float).reshape(-1, 2)
    h = np.broadcast_to(np.asarray(height_mm, float), (len(xy),))
    P = p['O'] + xy @ p['E'] - h[:, None] * p['n']            # n points from the camera down to the table
    x, y = P[:, 0] / P[:, 2], P[:, 1] / P[:, 2]
    k1, k2, p1, p2, k3 = (list(p['dist']) + [0.] * 5)[:5]
    r2 = x * x + y * y
    radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    K = p['K']
    return np.c_[xd * K[0, 0] + K[0, 2], yd * K[1, 1] + K[1, 2]]


def undistort(px, K, dist, iterations=200):
    """Inverse Brown–Conrady model (k1, k2, p1, p2, k3) by fixed-point iteration."""
    k1, k2, p1, p2, k3 = (list(dist) + [0.] * 5)[:5]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    xd = (px[:, 0] - cx) / fx
    yd = (px[:, 1] - cy) / fy
    x, y = xd.copy(), yd.copy()
    for _ in range(iterations):
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
        dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        x = (xd - dx) / radial
        y = (yd - dy) / radial
    return np.c_[x * fx + cx, y * fy + cy]
