from types import SimpleNamespace

import numpy as np
import pytest

from control.velocity_guard import FOOTPRINT, VelocityGuard, filter_velocity
from nav_msgs.msg import OccupancyGrid
from path_planning.planner_node import GridMap
from tf2_ros import TransformException


def make_grid(wall_column=None):
    msg = OccupancyGrid()
    msg.info.width = msg.info.height = 100
    msg.info.resolution = 0.05
    msg.info.origin.position.x = msg.info.origin.position.y = -2.5
    msg.info.origin.orientation.w = 1.0
    cells = np.zeros((100, 100), dtype=np.int8)
    if wall_column is not None:
        cells[:, wall_column] = 100
    msg.data = cells.flatten().tolist()
    return GridMap(msg, min_clearance=FOOTPRINT)


def test_unmapped_wall_brakes_before_footprint():
    points = np.array([[0.55, 0.0]])
    radii = np.array([FOOTPRINT])
    velocity = filter_velocity((0.50, 0.0), (0.0, 0.0), points, radii,
                               (0.0, 0.0, 0.0), make_grid(), 3.0)
    assert 0.0 < velocity[0] < 0.50
    assert velocity[1] == 0.0


def test_measured_motion_triggers_brake_even_for_slower_request():
    points = np.array([[0.55, 0.0]])
    radii = np.array([FOOTPRINT])
    assert filter_velocity((0.03, 0.0), (0.50, 0.0), points, radii,
                           (0.0, 0.0, 0.0), make_grid(), 3.0) == (0.0, 0.0)


def test_mapped_wall_limits_a_clear_scan():
    velocity = filter_velocity((0.5, 0.0), (0.0, 0.0), np.empty((0, 2)), np.empty(0),
                               (0.0, 0.0, 0.0), make_grid(wall_column=61), 3.0)
    assert 0.0 < velocity[0] < 0.5


def test_turn_at_a_wall_is_blocked_and_clear_turn_proceeds():
    grid = make_grid()
    radii = np.array([FOOTPRINT])
    turn = (0.0, 0.6)
    near = np.array([[0.0, 0.20]])
    clear = np.array([[0.0, 0.60]])
    assert filter_velocity(turn, (0.0, 0.0), near, radii, (0.0, 0.0, 0.0), grid, 3.0) == (0.0, 0.0)
    assert filter_velocity(turn, (0.0, 0.0), clear, radii,
                           (0.0, 0.0, 0.0), grid, 3.0) == pytest.approx(turn)


def test_lidar_transform_delay_can_use_only_a_fresh_projected_scan():
    latest = (object(), 2.0)
    previous = (object(), 1.9)
    cache = (previous, np.array([[1.0, 0.0]]))

    def missing_transform(_scan):
        raise TransformException('Scan arrived before the transform')

    guard = SimpleNamespace(
        scan=latest, scan_cache=cache, scan_points=missing_transform,
        fresh=lambda source, now, age: now - source[1] <= age,
    )
    assert VelocityGuard.latest_scan_points(guard, 2.0) is cache
    with pytest.raises(TransformException):
        VelocityGuard.latest_scan_points(guard, 2.3)

    guard.scan_points = lambda _scan: np.array([[0.8, 0.0]])
    assert VelocityGuard.latest_scan_points(guard, 2.0)[0] is latest
