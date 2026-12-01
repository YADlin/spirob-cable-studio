"""Image pixels -> millimetres in the robot's bending plane.

Two sources:

* ``CameraMap.from_lab_setup``: the Lab's saved comparison setup (one scale, rotation
  and shift). It has no lens model and, at 720p, was never checked against a ruler.
  It is marked ``calibrated=False``; ``fit`` refuses such data unless told otherwise.
* ``CameraMap.from_file``: a lens + plane calibration JSON for one image size::

      {"image_size": [1280, 720],
       "K": [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
       "dist": [k1, k2, p1, p2, k3],
       "H_plane_mm_from_undistorted_px": [[...], [...], [...]],
       "plane_height_m": 0.09, "ruler_check_mm": {...}}

  Pixels are undistorted (Brown–Conrady, iterative inverse), then mapped to the model
  plane by the homography. The plane coordinates are the Lab model frame: origin at
  link_002, x lateral, y along the neutral backbone.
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
        p = dict(K=np.asarray(doc['K'], float), dist=np.asarray(doc.get('dist', [0, 0, 0, 0, 0]), float),
                 H=np.asarray(doc['H_plane_mm_from_undistorted_px'], float), file=str(path))
        return cls('lens_and_plane', True, tuple(doc['image_size']), p)

    def describe(self):
        if self.source == 'lab_similarity':
            p = self.params
            return (f"Lab similarity map {p['pixels_per_m']:.1f} px/m, rotation {p['rotation_rad']:.5f} rad, "
                    f"origin ({p['translation_x_px']:.1f}, {p['translation_y_px']:.1f}) px; no lens model")
        return f"Lens + plane calibration from {self.params['file']} at {self.image_size}"

    def to_plane_mm(self, px):
        px = np.asarray(px, float).reshape(-1, 2)
        if self.source == 'lab_similarity':
            p = self.params
            c, s = np.cos(p['rotation_rad']), np.sin(p['rotation_rad'])
            R = np.array([[c, -s], [s, c]])
            # Lab forward map: px = ppm * (xy @ R.T) + t  ->  xy = (px - t) @ R / ppm
            t = np.array([p['translation_x_px'], p['translation_y_px']])
            return (px - t) @ R / p['pixels_per_m'] * 1000.
        und = undistort(px, self.params['K'], self.params['dist'])
        h = np.c_[und, np.ones(len(und))] @ self.params['H'].T
        return h[:, :2] / h[:, 2:3]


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
