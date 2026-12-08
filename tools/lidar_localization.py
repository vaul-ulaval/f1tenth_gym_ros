"""Offline lidar localization on a known occupancy map (scan-to-map matching).

Estimates the base_link pose of every scan of a rosbag in the map frame, independently of
wheel slip, so it can serve as the reference trajectory when comparing the simulator with
a real run (see sim_vs_real.py).

Method
------
- The map's occupied cells are turned into a distance field (distance to the nearest wall).
- Each scan is fitted to the map by minimizing the distance of its endpoints to the walls
  over the pose (x, y, yaw): robust (Huber) least squares, analytic Jacobian.
- The first pose comes from a brute-force search over the free space of the whole map
  (global localization), unless an initial pose is given.
- Each next scan starts from two predictions, constant velocity (from the last two lidar
  poses) and the odometry motion (EKF, its yaw comes from the IMU), and keeps the better fit.
  Wheel slip only makes the odometry prediction worse; it never enters the fitted pose.

Limitations: no motion de-skew (at 8 m/s the car moves ~0.2 m during one 25 ms sweep, so
expect a few cm of bias at speed), and the map must match the track when the bag was
recorded. Check the per-scan inlier ratio: it drops when the fit is lost.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import least_squares

D_CAP = 0.5  # distance above which a point counts as an outlier [m]
INLIER_DIST = 0.10  # point-to-wall distance counted as an inlier [m]
HUBER_SCALE = 0.05  # [m]
BEAM_STRIDE = 4  # use every 4th beam for tracking
GLOBAL_BEAM_STRIDE = 12  # and every 12th for the global search
MIN_RANGE, MAX_RANGE = 0.1, 20.0


@dataclass
class OccupancyMap:
    dist: np.ndarray  # distance to the nearest occupied cell [m], indexed [iy, ix], iy from the bottom
    grad_x: np.ndarray
    grad_y: np.ndarray
    resolution: float
    origin: tuple  # (x, y) of the lower-left corner of cell (0, 0)
    image: np.ndarray  # grey image, flipped so row 0 is the bottom (for plotting)

    @property
    def extent(self):
        h, w = self.dist.shape
        ox, oy = self.origin
        return (ox, ox + w * self.resolution, oy, oy + h * self.resolution)

    def _cells(self, pts: np.ndarray) -> np.ndarray:
        """Continuous (row, col) coordinates of world points (N, 2), cell centers at integers."""
        ox, oy = self.origin
        return np.vstack(((pts[:, 1] - oy) / self.resolution - 0.5,
                          (pts[:, 0] - ox) / self.resolution - 0.5))

    def distance(self, pts: np.ndarray, with_grad: bool = False):
        c = self._cells(pts)
        d = map_coordinates(self.dist, c, order=1, mode='nearest')
        if not with_grad:
            return d
        gx = map_coordinates(self.grad_x, c, order=1, mode='nearest')
        gy = map_coordinates(self.grad_y, c, order=1, mode='nearest')
        return d, gx, gy


def _read_pgm(path: Path) -> np.ndarray:
    """PGM reader for both binary (P5) and plain ASCII (P2) maps."""
    data = path.read_bytes()
    if data[:2] == b'P5':
        from PIL import Image
        return np.array(Image.open(path), dtype=np.float64)
    tokens = []
    for line in data.decode('ascii').splitlines():
        tokens.extend(line.split('#', 1)[0].split())
    if tokens[0] != 'P2':
        raise ValueError(f'{path}: unsupported image format {tokens[0]}')
    w, h, maxval = int(tokens[1]), int(tokens[2]), float(tokens[3])
    img = np.array(tokens[4:4 + w * h], dtype=np.float64).reshape(h, w)
    return img * 255.0 / maxval


def load_map(map_path: Path) -> OccupancyMap:
    """Load a ROS map_server map from its .yaml (or the path without extension)."""
    yaml_path = map_path if map_path.suffix == '.yaml' else map_path.with_suffix('.yaml')
    meta = yaml.safe_load(yaml_path.read_text())
    img_path = yaml_path.parent / meta['image']
    if img_path.suffix.lower() == '.pgm':
        img = _read_pgm(img_path)
    else:
        from PIL import Image
        img = np.array(Image.open(img_path).convert('L'), dtype=np.float64)
    img = np.flipud(img)  # row 0 = bottom = map origin
    occ_prob = img / 255.0 if meta.get('negate', 0) else (255.0 - img) / 255.0
    occupied = occ_prob > meta.get('occupied_thresh', 0.65)
    res = float(meta['resolution'])
    dist = distance_transform_edt(~occupied) * res
    gy, gx = np.gradient(dist, res)
    if abs(meta['origin'][2]) > 1e-6:
        raise ValueError('rotated map origins are not supported')
    return OccupancyMap(dist, gx, gy, res, (float(meta['origin'][0]), float(meta['origin'][1])), img)


def scan_points(ranges: np.ndarray, angles: np.ndarray, laser_x: float, stride: int) -> np.ndarray:
    """Scan endpoints in the base_link frame (laser assumed on the x axis, not rotated)."""
    r, a = ranges[::stride], angles[::stride]
    ok = np.isfinite(r) & (r > MIN_RANGE) & (r < MAX_RANGE)
    r, a = r[ok], a[ok]
    return np.column_stack((laser_x + r * np.cos(a), r * np.sin(a)))


def _transform(pose, pts):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return np.column_stack((x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]))


def fit_scan(omap: OccupancyMap, pts: np.ndarray, guess):
    """Refine a pose guess. Returns (pose, cost, inlier ratio)."""
    def residuals(p):
        return np.minimum(omap.distance(_transform(p, pts)), D_CAP)

    def jacobian(p):
        w = _transform(p, pts)
        d, gx, gy = omap.distance(w, with_grad=True)
        c, s = math.cos(p[2]), math.sin(p[2])
        dwx_dth = -s * pts[:, 0] - c * pts[:, 1]
        dwy_dth = c * pts[:, 0] - s * pts[:, 1]
        J = np.column_stack((gx, gy, gx * dwx_dth + gy * dwy_dth))
        J[d >= D_CAP] = 0.0
        return J

    sol = least_squares(residuals, np.asarray(guess, dtype=float), jac=jacobian,
                        loss='huber', f_scale=HUBER_SCALE, max_nfev=30, x_scale=[1.0, 1.0, 0.3])
    r = residuals(sol.x)
    return sol.x, float(sol.cost) / len(pts), float(np.mean(r < INLIER_DIST))


def global_localize(omap: OccupancyMap, pts: np.ndarray, angle_step_deg: float = 4.0):
    """Brute-force search of the pose over the whole free space. Returns (pose, inlier ratio)."""
    res = omap.resolution
    iy, ix = np.nonzero(omap.dist > 0.15)  # the car is at least 15 cm from any wall
    keep = (iy % 2 == 0) & (ix % 2 == 0)  # 10 cm grid
    ox, oy = omap.origin
    cx = ox + (ix[keep] + 0.5) * res
    cy = oy + (iy[keep] + 0.5) * res
    h, w = omap.dist.shape
    capped = np.minimum(omap.dist, D_CAP)
    best = []
    for th in np.deg2rad(np.arange(-180.0, 180.0, angle_step_deg)):
        c, s = math.cos(th), math.sin(th)
        px = c * pts[:, 0] - s * pts[:, 1]
        py = s * pts[:, 0] + c * pts[:, 1]
        for i0 in range(0, len(cx), 4000):
            X = cx[i0:i0 + 4000, None] + px[None, :]
            Y = cy[i0:i0 + 4000, None] + py[None, :]
            jx = np.clip(((X - ox) / res).astype(int), 0, w - 1)
            jy = np.clip(((Y - oy) / res).astype(int), 0, h - 1)
            score = capped[jy, jx].mean(axis=1)
            for k in np.argsort(score)[:5]:
                best.append((score[k], cx[i0 + k], cy[i0 + k], th))
    best.sort(key=lambda b: b[0])
    results = [fit_scan(omap, pts, b[1:]) for b in best[:30]]
    pose, _, inliers = max(results, key=lambda r: (r[2], -r[1]))
    return pose, inliers


def _relative(a, b):
    """Pose b expressed in the frame of pose a."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, _wrap(b[2] - a[2])])


def _compose(a, d):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1], _wrap(a[2] + d[2])])


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def interpolate_pose(traj: np.ndarray, t: float):
    """(x, y, yaw) of a trajectory array with columns t, x, y, yaw at time t."""
    x = np.interp(t, traj[:, 0], traj[:, 1])
    y = np.interp(t, traj[:, 0], traj[:, 2])
    yaw = np.interp(t, traj[:, 0], np.unwrap(traj[:, 3]))
    return np.array([x, y, _wrap(yaw)])


def localize(omap: OccupancyMap, scans, laser_x: float, odom: np.ndarray | None = None,
             initial_pose=None, log=print) -> np.ndarray:
    """
    Localize every scan.

    Args:
        scans: list of (t, ranges, angles).
        laser_x: laser position ahead of base_link [m].
        odom: optional array (t, x, y, yaw) used as a motion prediction.
        initial_pose: optional (x, y, yaw) in the map frame. Global search otherwise.

    Returns:
        array (N, 5): t, x, y, yaw, inlier ratio, base_link in the map frame.
    """
    t0, r0, a0 = scans[0]
    if initial_pose is None:
        pose, inl = global_localize(omap, scan_points(r0, a0, laser_x, GLOBAL_BEAM_STRIDE))
        log(f'global localization: x={pose[0]:.2f} y={pose[1]:.2f} '
            f'yaw={math.degrees(pose[2]):.1f} deg ({inl:.0%} of beams on walls)')
    pose, _, inl = fit_scan(omap, scan_points(r0, a0, laser_x, BEAM_STRIDE),
                            pose if initial_pose is None else initial_pose)
    out = [(t0, *pose, inl)]
    prev = None
    for k in range(1, len(scans)):
        t, ranges, angles = scans[k]
        pts = scan_points(ranges, angles, laser_x, BEAM_STRIDE)
        last = np.array(out[-1][1:4])
        guesses = [last]
        if prev is not None:  # constant velocity
            dt_prev = out[-1][0] - prev[0]
            scale = (t - out[-1][0]) / dt_prev if dt_prev > 0 else 1.0
            guesses.append(_compose(last, _relative(np.array(prev[1:4]), last) * scale))
        if odom is not None:
            d = _relative(interpolate_pose(odom, out[-1][0]), interpolate_pose(odom, t))
            guesses.append(_compose(last, d))
        best = None
        for g in guesses:
            fit = fit_scan(omap, pts, g)
            if best is None or fit[1] < best[1]:
                best = fit
        prev = out[-1]
        out.append((t, *best[0], best[2]))
        if k % 500 == 0:
            log(f'  localized {k}/{len(scans)} scans')
    return np.array(out)
