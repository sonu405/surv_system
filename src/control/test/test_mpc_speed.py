import numpy as np
import pytest

from control.mpc_controller import MPC


def make_controller():
    return MPC(
        12, 0.1, np.diag([1.0, 1.0, 0.2]), np.diag([0.65, 1.5]),
        np.diag([5.0, 5.0, 1.0]), 0.50, 1.0,
    )


def test_straight_cruise_increases_with_the_limit():
    controller = make_controller()
    horizon = np.arange(controller.N + 1) * controller.dt

    for speed_limit in (0.35, 0.50):
        cruise_speed = 0.96 * speed_limit
        reference = np.column_stack((horizon * cruise_speed, np.zeros((len(horizon), 2))))
        command, _, converged = controller.compute(np.zeros(3), reference, speed_limit=speed_limit)
        assert converged
        assert command[0] == pytest.approx(cruise_speed, abs=0.01)
        assert command[0] <= speed_limit


def test_speed_tracking_respects_turning_and_stopping():
    controller = make_controller()
    horizon = np.arange(controller.N + 1) * controller.dt
    reference = np.column_stack((horizon * 0.48, np.zeros((len(horizon), 2))))

    command, _, converged = controller.compute([0.0, 0.0, np.pi], reference)
    assert converged
    assert command[0] == pytest.approx(0.0, abs=0.01)

    command, _, converged = controller.compute(np.zeros(3), np.zeros_like(reference))
    assert converged
    assert command[0] == pytest.approx(0.0, abs=0.01)
