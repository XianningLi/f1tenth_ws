"""Check production DPC pose and reference helpers without ROS transport."""

import ast
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def helpers():
    source = Path(__file__).resolve().parents[1] / "scripts" / "dpc_node.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    node = next(item for item in tree.body if isinstance(item, ast.ClassDef) and item.name == "DPC")
    node.bases = []
    node.body = [item for item in node.body if isinstance(item, ast.FunctionDef)
                 and item.name in {"state_from_odometry", "virtual_point", "virtual_reference_trajectory"}]
    module = ast.Module(body=[ast.parse("from __future__ import annotations").body[0], node], type_ignores=[])
    scope = {"np": np, "math": math}
    exec(compile(module, str(source), "exec"), scope)
    return scope["DPC"]


@pytest.mark.parametrize("speed", [0.0, 0.3, 0.6, 1.2, 5.0])
def test_reference_spacing_stays_at_target_speed(helpers, speed):
    node = helpers()
    node.controller = SimpleNamespace(horizon=8, model_dt=0.2)
    node.virtual_origin = np.array([10.0, 20.0])
    node.virtual_yaw = math.pi / 2
    node.virtual_forward = np.array([0.0, 1.0])
    node.virtual_left = np.array([-1.0, 0.0])
    node.virtual_reference_speed = 0.6
    node.virtual_lane_width = 0.3
    node.virtual_lane_change_delay = 2.0
    node.experiment_reference_time = 2.0
    reference = node.virtual_reference_trajectory(np.array([10.0, 21.0, speed, math.pi / 2]))
    np.testing.assert_allclose(reference[0], 9.7)
    np.testing.assert_allclose(reference[1], 21.0 + np.arange(9) * 0.6 * 0.2)
    np.testing.assert_allclose(reference[2], 0.6)
    np.testing.assert_allclose(reference[3], math.pi / 2)


def odometry(speed=1.0, quaternion=(0.0, 0.0, 0.0, 1.0)):
    x, y, z, w = quaternion
    return SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=10.0, y=20.0),
        orientation=SimpleNamespace(x=x, y=y, z=z, w=w))),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=speed))))


@pytest.mark.parametrize("quaternion", [(0, 0, 0, 0), (0, 0, float("nan"), 1), (0, 0, 0, float("inf"))])
def test_bad_odometry_orientation_is_rejected(helpers, quaternion):
    with pytest.raises(ValueError):
        helpers.state_from_odometry(odometry(quaternion=quaternion))


def test_nonfinite_speed_is_preserved_for_feedback_validity_checks(helpers):
    state = helpers.state_from_odometry(odometry(speed=float("nan")))
    assert np.isnan(state[2])


def test_odometry_quaternion_is_normalized(helpers):
    state = helpers.state_from_odometry(odometry(quaternion=(0, 0, math.sqrt(2), math.sqrt(2))))
    np.testing.assert_allclose(state, [10, 20, 1, math.pi / 2])
