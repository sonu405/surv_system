import numpy as np
import pytest

from perception.camera_fusion import PersonKalman, floor_observation, intersect_floor, project_floor


def test_two_cameras_update_one_track_by_measurement_precision():
    track = PersonKalman()
    assert track.update(1.0, [1.0, 2.0], np.eye(2) * 0.04, 'north')
    assert track.update(1.0, [1.4, 2.0], np.eye(2) * 0.16, 'southeast')
    assert track.position == pytest.approx((1.08, 2.0))
    assert track.recent_sources() == ('north', 'southeast')
    assert track.covariance[0, 0] == pytest.approx(0.032)


def test_track_rejects_outliers_and_late_frames_then_reacquires():
    track = PersonKalman()
    noise = np.eye(2) * 0.04
    assert track.update(1.0, [1.0, 2.0], noise, 'north')
    assert not track.update(1.1, [30.0, 20.0], noise, 'robot')
    assert not track.update(0.5, [1.1, 2.0], noise, 'southwest')
    assert track.position == (1.0, 2.0)
    assert track.recent_sources() == ('north',)
    assert track.update(4.0, [6.0, 8.0], noise, 'southwest')
    assert track.position == (6.0, 8.0)
    assert track.recent_sources() == ('southwest',)


def test_alternating_cameras_track_a_walking_person():
    track = PersonKalman()
    for index in range(21):
        stamp = index * 0.2
        camera, bias = ('north', 0.10) if index % 2 == 0 else ('southeast', -0.10)
        assert track.update(stamp, [1.0 + 0.65 * stamp + bias, 2.0], np.eye(2) * 0.04, camera)
    assert track.position == pytest.approx((3.6, 2.0), abs=0.12)
    assert track.speed == pytest.approx(0.65, abs=0.17)


def test_ground_projection_and_pixel_covariance():
    assert project_floor(np.eye(3), 2.0, 1.0) == pytest.approx([2.0, 1.0])
    assert project_floor(-np.eye(3), 2.0, 1.0) is None
    origin = np.array([1.0, 2.0, 0.5])
    assert intersect_floor(origin, np.array([1.0, 0.5, -0.25])) == pytest.approx([3.0, 3.0])
    assert intersect_floor(origin, np.array([1.0, 0.0, 0.0])) is None

    def project(u, v):
        return np.array([0.02 * u, 0.08 * v])

    point, covariance = floor_observation(project, 20.0, 4.0, 1.0, 0.2)
    assert point == pytest.approx([0.4, 0.32])
    assert covariance.diagonal() == pytest.approx([0.0436, 0.0976])
