"""Test DPC feature layout, open-loop sequence rollout, and command units."""

import math

import numpy as np
import pytest

from dpc.dynamics import (
    VehicleLimits, acceleration_to_speed_command, clip_control,
    kinematic_step, make_tracking_features, rollout_sequence,
)


VEHICLE = VehicleLimits(0.33, 0.0, 6.0, 3.0, 0.4189)


def test_features_match_bundle_translation_invariant_interface():
    np.testing.assert_allclose(make_tracking_features(
        [100.0, 0.4, 2.0, 0.0], [101.0, 1.2, 4.0, 0.0]),
        [0.0, -0.8, 2.0, 0.0, 0.0, 4.0], atol=1e-7)


def test_features_project_map_poses_and_heading_into_road_frame():
    state = [9.6, 22.0, 2.0, math.pi / 2 + 0.1]
    reference = [8.8, 22.0, 4.0, math.pi / 2]
    np.testing.assert_allclose(make_tracking_features(state, reference),
                               [0.0, -0.8, 2.0, 0.1, 0.0, 4.0], atol=1e-7)


def test_rollout_uses_each_control_in_sequence_without_policy_calls():
    controls = np.array([[1.0, -2.0, 0.5], [0.0, 0.1, -0.1]])
    initial = np.array([10.0, 20.0, 1.0, 0.0])
    states, applied = rollout_sequence(initial, controls, 0.2, VEHICLE)
    assert states.shape == (4, 4)
    np.testing.assert_allclose(applied, controls)
    np.testing.assert_allclose(states[:, 0], initial)
    np.testing.assert_allclose(states[2], [1.0, 1.2, 0.8, 0.9])
    np.testing.assert_allclose(states[:, 1], [10.2, 20.0, 1.2, 0.0])
    assert states[3, 2] > 0.0
    np.testing.assert_allclose(initial, [10.0, 20.0, 1.0, 0.0])


def test_speed_command_uses_actual_command_period_not_rollout_step():
    assert acceleration_to_speed_command(2.0, 1.0, 0.1, VEHICLE) == pytest.approx(2.1)
    prediction = kinematic_step([0, 0, 2, 0], [1, 0], 0.2, VEHICLE)
    assert prediction[2] == pytest.approx(2.2)


@pytest.mark.parametrize("speed,acceleration,expected", [(5.9, 3, 6.0), (0.1, -3, 0.0)])
def test_command_and_prediction_obey_speed_limits(speed, acceleration, expected):
    assert acceleration_to_speed_command(speed, acceleration, 0.1, VEHICLE) == expected


def test_sequence_controls_obey_checkpoint_bounds():
    _, controls = rollout_sequence([0, 0, 1, 0], [[100, -100], [10, -10]], 0.2, VEHICLE)
    np.testing.assert_allclose(controls, [[3, -3], [0.4189, -0.4189]])


@pytest.mark.parametrize("dt", [0.0, -0.1, float("nan"), float("inf")])
def test_invalid_time_steps_are_rejected(dt):
    with pytest.raises(ValueError):
        rollout_sequence([0, 0, 1, 0], [[0], [0]], dt, VEHICLE)
    with pytest.raises(ValueError):
        acceleration_to_speed_command(1, 0, dt, VEHICLE)


@pytest.mark.parametrize("controls", [[], [[0, 0]], [[0], [float("nan")]], [[0], [float("inf")]]])
def test_invalid_sequences_are_rejected(controls):
    with pytest.raises(ValueError):
        rollout_sequence([0, 0, 1, 0], controls, 0.2, VEHICLE)


def test_invalid_input_values_do_not_turn_into_commands():
    with pytest.raises(ValueError):
        make_tracking_features([0, 0, float("nan"), 0], [0, 0, 1, 0])
    with pytest.raises(ValueError):
        clip_control([float("nan"), 0], VEHICLE)
