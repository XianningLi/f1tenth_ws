import math

import numpy as np
import pytest

from rpc.cbf import (CBFConfig, SafetyFilter, barrier_row, body_clearance,
                     project_2d, unsafe_polygon)
from rpc.dynamics import VehicleLimits, kinematic_step


VEHICLE = VehicleLimits(0.33, 0., 6., 3., 0.4189)
TRAFFIC = np.array([[3., 0., 1.6], [3.6, .6, 1.8]])


@pytest.mark.parametrize("kind", ["R", "E"])
@pytest.mark.parametrize("yaw", [0., .25, -.4])
def test_barrier_derivative_matches_continuous_bicycle(kind, yaw):
    c = CBFConfig(rho=.03)
    z = np.array([.1, .2, 2.1, yaw])
    other = np.array([3., .6, 1.7])
    u = np.array([-.3, .16])
    q = np.array([u[0], math.tan(u[1])])
    flow = np.array([z[2]*math.cos(yaw), z[2]*math.sin(yaw),
                     u[0], z[2]/VEHICLE.wheelbase*q[1]])
    traffic_flow = np.array([other[2], 0., 0.])
    h, A, b, _ = barrier_row(z, other, kind, c, VEHICLE.wheelbase)
    eps = 1e-6
    hp = barrier_row(z+eps*flow, other+eps*traffic_flow, kind, c, VEHICLE.wheelbase)[0]
    hm = barrier_row(z-eps*flow, other-eps*traffic_flow, kind, c, VEHICLE.wheelbase)[0]
    assert (hp-hm)/(2*eps)+c.gamma*h-c.rho == pytest.approx(b-A@q, abs=2e-8)


def test_projection_preserves_feasible_and_finds_weighted_face():
    A = np.array([[1., 1.], [-1, 0], [0, -1]])
    b = np.array([1., 0, 0])
    np.testing.assert_allclose(project_2d([.2, .3], A, b), [.2, .3])
    np.testing.assert_allclose(project_2d([1., 1.], A, b), [1/101, 100/101])
    np.testing.assert_allclose(project_2d([-2., 3.], A, b), [0, 1], atol=1e-10)


def test_projection_handles_infeasible_and_zero_rows():
    assert project_2d([0, 0], [[1, 0], [-1, 0]], [-1, -1]) is None
    assert project_2d([0, 0], [[0, 0]], [-1]) is None
    np.testing.assert_allclose(project_2d([1, 2], [[0, 0]], [0]), [1, 2])
    with pytest.raises(ValueError):
        project_2d([np.nan, 0], [[1, 0]], [1])


@pytest.mark.parametrize("mode", ["R", "E", "M"])
def test_filter_intervenes_and_satisfies_all_rows(mode):
    f = SafetyFilter(CBFConfig(mode=mode), VEHICLE, .05, .6)
    u = f.apply([0., 0., 2., 0.], [3., .1], TRAFFIC)
    assert u[0] < 3
    assert f.last["max_residual"] <= 1e-9
    assert all(row["h"] > 0 for row in f.last["barriers"])
    assert u[1] == pytest.approx(.1)  # No first-order steering authority at psi=0.


def test_body_clearance_uses_asymmetric_corners_and_latches():
    c = CBFConfig()
    z = [0, .46, 2, .2]
    expected = .46+c.body_rear*math.sin(.2)-c.body_half_width*math.cos(.2)-.3
    assert body_clearance(z, .6, c) == pytest.approx(expected)
    f = SafetyFilter(c, VEHICLE, .05, .6)
    f.apply([0, .450999, 2, 0], [0, 0], TRAFFIC)
    assert not f.released
    f.apply([0, .452, 2, 0], [0, 0], TRAFFIC)
    assert f.released
    f.apply([0, 0, 2, 0], [0, 0], TRAFFIC)
    assert not f.last["barriers"][0]["active"]
    assert f.last["barriers"][1]["active"]
    assert not SafetyFilter(c, VEHICLE, .05, .6).released


def test_speed_bound_is_in_projection():
    f = SafetyFilter(CBFConfig(), VEHICLE, .05, .6)
    far = TRAFFIC.copy()
    far[:, 0] += 100
    u = f.apply([0, 0, 5.99, 0], [3, 0], far)
    assert u[0] == pytest.approx(.2)


def test_infeasible_filter_never_returns_nominal():
    f = SafetyFilter(CBFConfig(mode="R"), VEHICLE, .05, .6)
    with pytest.raises(RuntimeError, match="infeasible"):
        f.apply([100, 0, 2, 0], [3, 0], TRAFFIC)
    assert f.last["status"] == "infeasible"


def test_none_bypass_and_input_validation():
    f = SafetyFilter(CBFConfig(mode="None"), VEHICLE, .05, .6)
    np.testing.assert_allclose(f.apply([0, 0, 2, 0], [2, .2], TRAFFIC), [2, .2])
    assert not any(row["active"] for row in f.last["barriers"])
    with pytest.raises(ValueError):
        f.apply([0, 0, 2, 0], [0, 0], TRAFFIC[:1])
    with pytest.raises(ValueError):
        f.apply([0, 0, np.nan, 0], [0, 0], TRAFFIC)
    with pytest.raises(ValueError):
        CBFConfig(tau=-1)


def test_visual_boundary_is_actual_barrier_zero_set():
    c = CBFConfig()
    state = np.array([.1, .2, 2., .2])
    other = TRAFFIC[0]
    for xy in unsafe_polygon(state, other, "E", c):
        point_state = state.copy()
        point_state[:2] = xy
        assert barrier_row(point_state, other, "E", c, VEHICLE.wheelbase)[0] == pytest.approx(0, abs=1e-12)
    rectangle = unsafe_polygon(state, other, "R", c)
    point_state = state.copy()
    point_state[:2] = rectangle[0]
    assert barrier_row(point_state, other, "R", c, VEHICLE.wheelbase)[0] == pytest.approx(0)
    point_state[0] += .1
    assert barrier_row(point_state, other, "R", c, VEHICLE.wheelbase)[0] < 0


@pytest.mark.parametrize("mode", ["R", "E", "M"])
def test_fifteen_second_closed_loop_with_simple_nominal_policy(mode):
    # Exercises sampled filtering and release, not a substitute for checkpoint/ROS validation.
    c = CBFConfig(mode=mode)
    f = SafetyFilter(c, VEHICLE, .05, .6)
    state = np.array([0., 0., 2., 0.])
    for step in range(300):
        t = step*.05
        traffic = TRAFFIC.copy()
        traffic[:, 0] += traffic[:, 2]*t
        target = .6 if t >= 2 else 0.
        nominal = np.array([np.clip(2*(2-state[2]), -3, 3),
                            np.clip(.6*(target-state[1])-1.1*state[3], -.4189, .4189)])
        control = f.apply(state, nominal, traffic)
        assert f.last["max_residual"] <= 1e-9
        assert min(row["h"] for row in f.last["barriers"] if row["active"]) > -1e-3
        for _ in range(5):
            state = kinematic_step(state, control, .01, VEHICLE)
    assert f.released
    assert abs(state[1]-.6) < .05
