"""Project camera observations onto the floor and fuse one person track."""
import math

import numpy as np


def project_floor(inverse_homography, u, v):
    """Return a ground point from a fixed-camera homography."""
    point = inverse_homography @ [u, v, 1.0]
    if point[2] <= 1e-8:
        return None
    return point[:2] / point[2]


def intersect_floor(origin, ray):
    """Intersect a forward camera ray, expressed in map coordinates, with z=0."""
    if origin[2] <= 0.0 or ray[2] >= -1e-6:
        return None
    scale = -origin[2] / ray[2]
    return origin[:2] + scale * ray[:2]


def floor_observation(project, u, v, confidence, camera_error):
    """Propagate box-foot pixel uncertainty into metres for the Kalman update."""
    point = project(u, v)
    horizontal = project(u + 2.0, v)
    vertical = project(u, v + 2.0)
    if any(value is None for value in (point, horizontal, vertical)):
        return None
    jacobian = np.column_stack((horizontal - point, vertical - point)) / 2.0
    pixel_error = 3.0 + 3.0 * (1.0 - confidence)
    covariance = pixel_error**2 * (jacobian @ jacobian.T) + np.eye(2) * camera_error**2
    if not np.isfinite(covariance).all() or np.trace(covariance) > 4.0:
        return None
    return point, covariance


class PersonKalman:
    """Constant-velocity filter for a single person observed by several cameras."""

    max_gap = 2.5
    reorder_tolerance = 0.25

    def __init__(self):
        self.reset()

    def reset(self):
        self.stamp = None
        self.state = None
        self.covariance = None
        self.sources = {}

    def update(self, stamp, point, noise, camera):
        """Accept a timestamped position, or reject stale data and large outliers."""
        point = np.asarray(point, dtype=float)
        if not math.isfinite(stamp) or not np.isfinite(point).all():
            return False
        previous = self.stamp
        if previous is None or stamp - previous > self.max_gap:
            self.reset()
            self.state = np.array([*point, 0.0, 0.0])
            self.covariance = np.eye(4)
            self.covariance[:2, :2] = noise
            self.covariance[2:, 2:] *= 0.65
        else:
            if stamp < previous - self.reorder_tolerance:
                return False
            # Camera exposure times can differ slightly within an inference turn.
            dt = max(0.0, stamp - previous)
            transition = np.eye(4)
            transition[:2, 2:] = np.eye(2) * dt
            acceleration = np.vstack((np.eye(2) * (0.5 * dt**2), np.eye(2) * dt))
            predicted = transition @ self.state
            cov = transition @ self.covariance @ transition.T + 1.2**2 * (acceleration @ acceleration.T)
            innovation = point - predicted[:2]
            residual = cov[:2, :2] + noise
            if innovation @ np.linalg.solve(residual, innovation) > 11.83:
                return False
            gain = np.linalg.solve(residual, cov[:2, :]).T
            self.state = predicted + gain @ innovation
            correction = np.eye(4)
            correction[:, :2] -= gain
            self.covariance = correction @ cov @ correction.T + gain @ noise @ gain.T
        self.stamp = stamp if previous is None else max(stamp, previous)
        self.sources[camera] = stamp
        return True

    @property
    def position(self):
        return tuple(self.state[:2])

    @property
    def speed(self):
        return math.hypot(*self.state[2:])

    def recent_sources(self):
        return tuple(name for name, stamp in self.sources.items() if self.stamp - stamp <= self.max_gap)
