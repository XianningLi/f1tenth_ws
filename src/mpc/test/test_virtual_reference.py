"""Check MPC virtual-reference speed consistency without ROS or solver packages."""

import ast
from dataclasses import dataclass, field
import math
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def node():
    """Load the production configuration and pure reference/model methods."""
    source = Path(__file__).resolve().parents[1] / "scripts" / "mpc_node.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    classes = {item.name: item for item in tree.body if isinstance(item, ast.ClassDef)}
    controller = classes["MPC"]
    controller.bases = []
    controller.body = [
        item for item in controller.body
        if isinstance(item, ast.FunctionDef)
        and item.name in {"virtual_point", "calc_virtual_ref_trajectory", "get_model_matrix"}
    ]
    scope = {"np": np, "math": math, "dataclass": dataclass, "field": field,
             "__name__": __name__}
    module = ast.Module(body=[classes["mpc_config"], classes["State"], controller], type_ignores=[])
    exec(compile(module, str(source), "exec"), scope)
    result = scope["MPC"]()
    result.config = scope["mpc_config"]()
    result.make_state = scope["State"]
    result.virtual_origin = np.array([2.5, -1.3])
    result.virtual_yaw = 0.0
    result.virtual_forward = np.array([1.0, 0.0])
    result.virtual_left = np.array([0.0, 1.0])
    result.virtual_reference_speed = 0.6
    result.virtual_lane_width = 0.3
    result.virtual_lane_change_delay = 2.0
    result.experiment_reference_time = 0.0
    return result


@pytest.mark.parametrize("reference_speed,measured_speed", [
    (0.6, 0.0), (0.6, 0.2), (0.6, 0.6), (0.6, 1.0), (0.6, 6.0),
    (0.05, 0.4), (1.2, 0.3), (1.2, 2.0),
])
@pytest.mark.parametrize("elapsed", [0.0, 2.0])
@pytest.mark.parametrize("heading", [0.0, 0.7, -1.2])
def test_position_progression_matches_reference_speed(node, reference_speed, measured_speed,
                                                     elapsed, heading):
    node.virtual_reference_speed = reference_speed
    node.virtual_yaw = heading
    node.virtual_forward = np.array([math.cos(heading), math.sin(heading)])
    node.virtual_left = np.array([-math.sin(heading), math.cos(heading)])
    node.experiment_reference_time = elapsed
    position = node.virtual_origin + 0.8 * node.virtual_forward + 0.08 * node.virtual_left
    state = node.make_state(x=position[0], y=position[1], v=measured_speed, yaw=heading + 0.1)

    reference = node.calc_virtual_ref_trajectory(state)

    assert reference.shape == (4, node.config.TK + 1)
    local = reference[:2].T - node.virtual_origin
    longitudinal = local @ node.virtual_forward
    lateral = local @ node.virtual_left
    expected_distance = 0.8 + np.arange(node.config.TK + 1) * reference_speed * node.config.DTK
    np.testing.assert_allclose(longitudinal, expected_distance, atol=1e-12)
    np.testing.assert_allclose(lateral, 0.3 if elapsed >= 2.0 else 0.0, atol=1e-12)
    np.testing.assert_allclose(reference[2], reference_speed)
    np.testing.assert_allclose(reference[3], heading)


def test_reference_origin_stays_clamped_to_scene_start(node):
    position = node.virtual_origin - node.virtual_forward
    state = node.make_state(x=position[0], y=position[1], v=1.0, yaw=0.0)

    reference = node.calc_virtual_ref_trajectory(state)

    np.testing.assert_allclose(reference[:2, 0], node.virtual_origin)
    np.testing.assert_allclose(np.diff(reference[0]), 0.6 * node.config.DTK)


def longitudinal_optimum(node, state, reference):
    """Solve the straight-road acceleration subproblem using production weights.

    On a straight road with zero lateral/heading error, steering is zero and
    longitudinal dynamics decouple. Check feasibility so this unconstrained
    least-squares optimum also solves the constrained longitudinal QP.
    """
    config = node.config
    horizon = config.TK
    transition, inputs, affine = node.get_model_matrix(state.v, 0.0, 0.0)
    free = np.array([state.x, state.y, state.v, 0.0])
    influence = np.zeros((config.NXK, horizon))
    difference = np.diff(np.eye(horizon), axis=0)
    hessian = config.Rk[0, 0] * np.eye(horizon) + config.Rdk[0, 0] * difference.T @ difference
    rhs = np.zeros(horizon)
    free_states, influences = [], []
    for step in range(horizon + 1):
        weight = config.Qfk if step == horizon else config.Qk
        hessian += influence.T @ weight @ influence
        rhs += influence.T @ weight @ (reference[:, step] - free)
        free_states.append(free.copy())
        influences.append(influence.copy())
        if step < horizon:
            free = transition @ free + affine
            influence = transition @ influence
            influence[:, step] += inputs[:, 0]
    acceleration = np.linalg.solve(hessian, rhs)
    predicted = np.array([base + gain @ acceleration
                          for base, gain in zip(free_states, influences)])
    assert np.max(np.abs(acceleration)) <= config.MAX_ACCEL + 1e-9
    assert np.min(predicted[:, 2]) >= config.MIN_SPEED - 1e-9
    assert np.max(predicted[:, 2]) <= config.MAX_SPEED + 1e-9
    return acceleration, predicted


def test_overspeed_reference_prompts_immediate_deceleration(node):
    state = node.make_state(x=2.5, y=-1.3, v=1.0, yaw=0.0)
    reference = node.calc_virtual_ref_trajectory(state)

    acceleration, predicted = longitudinal_optimum(node, state, reference)

    assert acceleration[0] < -0.5
    assert predicted[1, 2] < state.v - 0.1


def test_straight_reference_needs_no_acceleration_at_target_speed(node):
    state = node.make_state(x=2.5, y=-1.3, v=0.6, yaw=0.0)
    acceleration, predicted = longitudinal_optimum(node, state, node.calc_virtual_ref_trajectory(state))

    np.testing.assert_allclose(acceleration, 0.0, atol=1e-10)
    np.testing.assert_allclose(predicted[:, 2], 0.6, atol=1e-10)


def test_receding_longitudinal_model_returns_to_target_speed(node):
    """Ideal speed-command tracking check, not a real-vehicle guarantee."""
    state = node.make_state(x=2.5, y=-1.3, v=1.0, yaw=0.0)
    for _ in range(12):
        reference = node.calc_virtual_ref_trajectory(state)
        acceleration, _ = longitudinal_optimum(node, state, reference)
        state.x += state.v * 0.1
        state.v = float(np.clip(state.v + acceleration[0] * node.config.DTK,
                               node.config.MIN_SPEED, node.config.MAX_SPEED))

    assert state.v == pytest.approx(node.virtual_reference_speed, abs=1e-3)
