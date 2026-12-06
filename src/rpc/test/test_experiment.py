"""Test startup and experiment boundaries without ROS hardware."""

import csv
import importlib
import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest


@pytest.fixture(params=["rpc", "mpc", "dpc"])
def experiment(request):
    return pytest.importorskip(request.param + ".experiment")


def test_startup_ramp_accumulates_even_when_wheels_are_stopped(experiment):
    gate = experiment.StartupGate(target_speed=1.0)
    assert gate.update(0.0, 0.0, True, True) == 0.0
    assert gate.update(0.1, 0.0, True, True) == pytest.approx(0.3)
    assert gate.update(0.2, 0.0, True, True) == pytest.approx(0.6)
    for index in range(3, 40):
        gate.update(index * 0.1, 0.0, True, True)
    assert gate.command_speed == pytest.approx(1.0)
    assert gate.phase == "STARTUP"


def test_boost_matches_full_forward_command_then_returns_to_target(experiment):
    gate = experiment.StartupGate(target_speed=0.6)
    assert gate.update(0.0, 0.0, True, True) == 1.0
    assert gate.phase == "BOOSTING"
    assert gate.update(0.2, 0.0, True, True) == 1.0
    assert gate.stable_since is None
    assert gate.update(0.3, 0.21, True, True) == 1.0
    assert gate.phase == "BOOSTING"
    assert gate.stable_since is None
    gate.update(0.4, 0.6, True, True)
    assert gate.phase == "STABILIZING"
    gate.update(1.39, 0.6, True, True)
    assert gate.phase == "STABILIZING"
    assert gate.update(1.41, 0.6, True, True) is None
    assert gate.phase == "PREPARING"


def test_boost_timeout_stops_and_does_not_retry_while_rb_is_held(experiment):
    gate = experiment.StartupGate(target_speed=0.6, boost_duration=1.0)
    gate.update(0.0, 0.0, True, True)
    assert gate.update(0.99, 0.0, True, True) == 1.0
    assert gate.update(1.0, 0.0, True, True) == 0.0
    assert gate.phase == "ABORTED"
    assert gate.abort_reason == "startup_boost_timeout"
    assert gate.update(1.1, 0.0, True, True) == 0.0
    gate.update(1.2, 0.0, False, True)
    assert gate.update(1.3, 0.0, True, True) == 1.0


@pytest.mark.parametrize("feedback_ok,enabled", [(False, True), (True, False)])
def test_boost_is_cancelled_by_feedback_loss_or_rb_release(experiment, feedback_ok, enabled):
    gate = experiment.StartupGate(target_speed=0.6)
    gate.update(0.0, 0.0, True, True)
    assert gate.update(0.1, 0.0, enabled, feedback_ok) == 0.0
    assert gate.phase == ("ABORTED" if enabled else "WAITING")


def test_moving_vehicle_below_band_keeps_boosting_until_lower_bound(experiment):
    gate = experiment.StartupGate(target_speed=0.6)
    assert gate.update(0.0, 0.3, True, True) == 1.0
    assert gate.phase == "BOOSTING"
    assert gate.update(0.1, 0.49, True, True) == 1.0
    assert gate.stable_since is None
    assert gate.update(0.2, 0.5, True, True) == 0.6
    assert gate.phase == "STABILIZING"


def test_boost_can_be_disabled_or_skipped_for_a_higher_target(experiment):
    disabled = experiment.StartupGate(target_speed=0.6, boost_speed=0.0)
    assert disabled.update(0.0, 0.0, True, True) == 0.0
    assert disabled.update(0.1, 0.0, True, True) == pytest.approx(0.3)
    higher_target = experiment.StartupGate(target_speed=1.2)
    assert higher_target.update(0.0, 0.0, True, True) == 0.0
    assert higher_target.phase == "STARTUP"


def test_boost_is_not_repeated_when_speed_drops_after_breakaway(experiment):
    gate = experiment.StartupGate(target_speed=0.6)
    gate.update(0.0, 0.0, True, True)
    gate.update(0.2, 0.6, True, True)
    assert gate.update(0.4, 0.0, True, True) == 0.6
    assert gate.phase == "STARTUP"


def test_requires_one_full_second_of_measured_speed_stability(experiment):
    gate = experiment.StartupGate(target_speed=0.6)
    gate.update(0.0, 0.6, True, True)
    assert gate.phase == "STABILIZING"
    gate.update(0.99, 0.6, True, True)
    assert gate.phase == "STABILIZING"
    assert gate.update(1.0, 0.6, True, True) is None
    assert gate.phase == "PREPARING"


def test_startup_never_commands_above_target_when_already_moving(experiment):
    gate = experiment.StartupGate(target_speed=0.6)
    assert gate.update(0.0, 1.0, True, True) == 0.6
    assert gate.phase == "STARTUP"
    assert gate.stable_since is None
    assert gate.update(0.1, 0.7, True, True) == 0.6
    assert gate.phase == "STABILIZING"


def test_speed_fluctuations_away_from_target_do_not_reset_timer(experiment):
    gate = experiment.StartupGate(target_speed=0.6)
    gate.update(0.0, 0.6, True, True)
    for now, speed in [(0.2, 0.7), (0.4, 0.35), (0.7, 0.8), (0.99, 0.5)]:
        gate.update(now, speed, True, True)
        assert gate.stable_since == 0.0
        assert gate.phase == "STABILIZING"
    assert gate.update(1.0, 0.67, True, True) is None
    assert gate.phase == "PREPARING"


@pytest.mark.parametrize("near_zero_speed", [0.0, 0.05, 0.1])
def test_only_near_zero_speed_clears_timer_and_requires_target_again(experiment, near_zero_speed):
    gate = experiment.StartupGate(target_speed=0.6)
    gate.update(0.0, 0.6, True, True)
    gate.update(0.4, near_zero_speed, True, True)
    assert gate.stable_since is None
    assert gate.phase == "STARTUP"
    gate.update(0.5, 0.3, True, True)
    assert gate.stable_since is None
    gate.update(0.6, 0.6, True, True)
    assert gate.stable_since == 0.6
    gate.update(1.59, 0.3, True, True)
    assert gate.phase == "STABILIZING"
    gate.update(1.61, 0.3, True, True)
    assert gate.phase == "PREPARING"


def test_near_zero_threshold_can_be_configured(experiment):
    gate = experiment.StartupGate(target_speed=0.6, zero_speed_threshold=0.2)
    gate.update(0.0, 0.6, True, True)
    gate.update(0.4, 0.15, True, True)
    assert gate.stable_since is None


@pytest.mark.parametrize("threshold", [-0.1, 0.6, float("nan"), float("inf")])
def test_invalid_near_zero_threshold_is_rejected(experiment, threshold):
    with pytest.raises(ValueError, match="startup_zero_speed_threshold"):
        experiment.StartupGate(target_speed=0.6, zero_speed_threshold=threshold)


def test_lost_feedback_aborts_running_experiment_until_rb_released(experiment):
    gate = experiment.StartupGate(target_speed=0.6)
    gate.update(0.0, 0.6, True, True)
    gate.update(2.0, 0.6, True, True)
    gate.phase = "RUNNING"  # A first successful command publication commits takeover.
    assert gate.update(2.1, 0.6, True, False) == 0.0
    assert gate.phase == "ABORTED"
    gate.update(2.2, 0.6, True, True)
    assert gate.phase == "ABORTED"
    gate.update(2.3, 0.6, False, True)
    gate.update(2.4, 0.6, True, True)
    assert gate.phase == "STABILIZING"
    assert gate.stable_since == 2.4


def test_unreachable_target_times_out_instead_of_starting_scenario(experiment):
    gate = experiment.StartupGate(target_speed=0.6, startup_timeout=3.0)
    gate.update(0.0, 0.0, True, True)
    assert gate.update(3.0, 0.0, True, True) == 0.0
    assert gate.phase == "ABORTED"
    assert gate.abort_reason == "startup_timeout"


def test_two_mps_startup_uses_fast_ramp_without_legacy_low_speed_boost(experiment):
    gate = experiment.StartupGate(target_speed=2.0)
    assert gate.acceleration == 3.0
    for step in range(8):
        command = gate.update(step * 0.1, min(1.8, step * 0.2), True, True)
        assert command == pytest.approx(min(2.0, step * 0.3))
        assert gate.phase == "STARTUP"
        assert gate.stable_since is None
    assert gate.command_speed == 2.0
    assert gate.update(0.8, 2.0, True, True) == 2.0
    assert gate.phase == "STABILIZING"
    assert gate.update(1.79, 2.0, True, True) == 2.0
    assert gate.update(1.81, 2.0, True, True) is None
    assert gate.phase == "PREPARING"


def test_two_mps_startup_waits_for_measured_target_not_just_command(experiment):
    gate = experiment.StartupGate(target_speed=2.0)
    for step in range(8):
        gate.update(step * 0.1, 0.0, True, True)
    for now in (1.0, 5.0, 16.0, 30.0):
        assert gate.update(now, 1.89, True, True) == 2.0
        assert gate.phase == "STARTUP"
        assert gate.stable_since is None
    gate.update(30.1, 1.9, True, True)
    assert gate.update(31.09, 2.0, True, True) == 2.0
    assert gate.update(31.11, 2.0, True, True) is None


def test_two_mps_hold_keeps_existing_near_zero_reset_rule(experiment):
    gate = experiment.StartupGate(target_speed=2.0)
    gate.update(0.0, 2.0, True, True)
    assert gate.update(0.4, 1.8, True, True) == 2.0
    assert gate.stable_since == 0.0
    gate.update(0.5, 0.1, True, True)
    assert gate.stable_since is None
    gate.update(0.6, 1.89, True, True)
    assert gate.stable_since is None
    gate.update(0.7, 1.9, True, True)
    assert gate.update(1.69, 2.0, True, True) == 2.0
    assert gate.update(1.71, 2.0, True, True) is None


@pytest.mark.parametrize("measured_speed", [1.9, 1.95, 2.0, 2.05, 2.1])
def test_two_mps_startup_accepts_inclusive_speed_band(experiment, measured_speed):
    gate = experiment.StartupGate(target_speed=2.0)
    for step in range(8):
        gate.update(step * 0.1, 0.0, True, True)
    assert gate.update(0.8, measured_speed, True, True) == 2.0
    assert gate.phase == "STABILIZING"
    assert gate.stable_since == 0.8
    assert gate.target_speed == 2.0
    assert gate.update(1.79, measured_speed, True, True) == 2.0
    assert gate.update(1.81, measured_speed, True, True) is None
    assert gate.phase == "PREPARING"


@pytest.mark.parametrize("measured_speed", [1.899999, 2.100001, 2.5])
def test_two_mps_startup_rejects_initial_speed_outside_band(experiment, measured_speed):
    gate = experiment.StartupGate(target_speed=2.0)
    for step in range(8):
        gate.update(step * 0.1, 0.0, True, True)
    for now in (0.8, 1.8, 5.0):
        assert gate.update(now, measured_speed, True, True) == 2.0
        assert gate.stable_since is None
        assert gate.phase == "STARTUP"
    gate.update(5.1, 2.1, True, True)
    assert gate.phase == "STABILIZING"
    assert gate.update(6.11, 2.1, True, True) is None


def test_speed_band_regression_for_car_that_never_reaches_exact_target(experiment):
    gate = experiment.StartupGate(target_speed=2.0)
    assert gate.update(0.0, 1.95, True, True) == 1.95
    assert gate.update(0.1, 1.95, True, True) == 2.0
    assert gate.stable_since == 0.1
    assert gate.update(1.09, 1.95, True, True) == 2.0
    assert gate.update(1.11, 1.95, True, True) is None


def test_speed_band_does_not_reset_hold_for_nonzero_fluctuations(experiment):
    gate = experiment.StartupGate(target_speed=2.0)
    gate.update(0.0, 2.1, True, True)
    for now, speed in ((0.2, 1.8), (0.4, 2.2), (0.99, 1.5)):
        assert gate.update(now, speed, True, True) == 2.0
        assert gate.stable_since == 0.0
    assert gate.update(1.01, 1.8, True, True) is None


def test_optional_boost_stops_at_lower_bound_but_overspeed_does_not_qualify(experiment):
    gate = experiment.StartupGate(target_speed=2.0, boost_speed=2.5)
    assert gate.update(0.0, 0.0, True, True) == 2.5
    assert gate.update(0.1, 2.2, True, True) == 2.0
    assert gate.phase == "STARTUP"
    assert gate.stable_since is None
    assert gate.update(0.2, 2.1, True, True) == 2.0
    assert gate.phase == "STABILIZING"


@pytest.mark.parametrize("tolerance", [-0.1, 1.9, 2.5, float("nan"), float("inf")])
def test_invalid_speed_tolerance_is_rejected(experiment, tolerance):
    with pytest.raises(ValueError, match="startup_speed_tolerance"):
        experiment.StartupGate(target_speed=2.0, speed_tolerance=tolerance)


def test_zero_speed_tolerance_requires_exact_target(experiment):
    gate = experiment.StartupGate(target_speed=2.0, speed_tolerance=0.0)
    gate.update(0.0, 2.01, True, True)
    assert gate.stable_since is None
    gate.update(0.1, 1.99, True, True)
    assert gate.stable_since is None
    gate.update(0.2, 2.0, True, True)
    assert gate.stable_since == 0.2


def test_all_node_and_launch_defaults_select_two_mps_fast_startup():
    import ast
    from pathlib import Path

    workspace = Path(__file__).resolve().parents[3]
    for package in ("mpc", "rpc", "dpc"):
        root = workspace / "src" / package
        launch = ast.parse((root / "launch" / (package + "_launch.py")).read_text(encoding="utf-8"))
        defaults = next(ast.literal_eval(item.value) for item in ast.walk(launch)
                        if isinstance(item, ast.Assign) and any(isinstance(target, ast.Name)
                           and target.id == "experiment_defaults" for target in item.targets))
        assert float(defaults["virtual_reference_speed"]) == 2.0
        assert float(defaults["startup_speed"]) == -1.0
        assert float(defaults["startup_acceleration"]) == 3.0
        assert float(defaults["startup_speed_tolerance"]) == 0.1
        assert float(defaults["startup_stable_duration"]) == 1.0
        assert float(defaults["startup_boost_speed"]) < 2.0
        assert float(defaults["startup_timeout"]) == 0.0
        node = ast.parse((root / "scripts" / (package + "_node.py")).read_text(encoding="utf-8"))
        declaration = next(item for item in ast.walk(node) if isinstance(item, ast.Call)
                           and isinstance(item.func, ast.Attribute) and item.func.attr == "declare_parameter"
                           and item.args and isinstance(item.args[0], ast.Constant)
                           and item.args[0].value == "virtual_reference_speed")
        assert ast.literal_eval(declaration.args[1]) == 2.0


@pytest.fixture
def node(experiment, tmp_path, monkeypatch):
    # ROS imports are confined to setup; the harness supplies its Node API.
    qos_module = ModuleType("rclpy.qos")
    qos_module.qos_profile_sensor_data = object()
    sensor_module = ModuleType("sensor_msgs.msg")
    sensor_module.Joy = object
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_module)
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", sensor_module)
    clock = [0.0]
    monkeypatch.setattr(experiment.time, "monotonic", lambda: clock[0])

    class Harness(experiment.ExperimentNodeMixin):
        def __init__(self):
            self.parameters = {
                "save_run_data": True,
                "log_directory": str(tmp_path),
            }
            self.virtual_reference_speed = 0.6
            self.control_period = 0.1
            self.commands = []
            self.publications = []
            self.publication_delay = 0.0
            self.scenarios = []
            self.messages = []
            self.marker_clears = 0
            self.clock = clock
            self.setup_experiment("RPC", 2, 6.0, 3.0)
            self._experiment_drive_publisher = SimpleNamespace(publish=self.record_publication)

        def record_publication(self, message):
            self.clock[0] += self.publication_delay
            self.publications.append((
                self.clock[0], message.drive.speed, message.drive.steering_angle,
            ))

        def publish_valid_command(self):
            return self.publish_controller_command(SimpleNamespace(
                header=SimpleNamespace(stamp=None),
                drive=SimpleNamespace(speed=0.6, steering_angle=0.0),
            ))

        def declare_parameter(self, name, value):
            self.parameters.setdefault(name, value)

        def get_parameter(self, name):
            return SimpleNamespace(value=self.parameters[name])

        def create_subscription(self, *args):
            return args

        def get_logger(self):
            return SimpleNamespace(
                info=self.messages.append, error=self.messages.append,
                debug=self.messages.append, warn=self.messages.append,
            )

        def get_clock(self):
            stamp = SimpleNamespace(
                nanoseconds=int(self.clock[0] * 1.0e9), to_msg=lambda: None,
            )
            return SimpleNamespace(now=lambda: stamp)

        def publish_experiment_command(self, speed):
            self.commands.append((speed, 0.0))

        def clear_experiment_markers(self):
            self.marker_clears += 1

        def start_experiment_scenario(self, state):
            self.scenarios.append(state.copy())

        def tick(self, now, speed=0.6, rb=True, lb=False, joy=True, odometry=True):
            self.clock[0] = now
            if joy:
                self.experiment_joy_callback(
                    SimpleNamespace(buttons=[0, 0, 0, 0, int(lb), int(rb)])
                )
            if odometry:
                self.note_experiment_odometry()
            return self.prepare_experiment(np.array([now, 2.0, speed, 0.4]))

        def write_sample(self):
            self.write_run_log(
                status="ok", timings={}, state=np.zeros(4),
                reference=np.zeros((4, 3)), predicted_states=np.zeros((4, 3)),
                predicted_controls=np.zeros((2, 2)),
                command_acceleration=0.0, command_steering=0.0, command_speed=0.6,
            )

    return Harness()


def test_scenario_and_csv_start_only_after_settling_and_restart_per_hold(node, tmp_path):
    assert not node.tick(0.0, rb=False)
    assert not node.tick(0.1)
    assert not node.tick(1.09)
    assert not node.scenarios
    assert not list(tmp_path.glob("*.csv"))
    assert node.tick(1.11)
    np.testing.assert_allclose(node.scenarios[0], [1.11, 2.0, 0.6, 0.4])
    assert node.experiment_start_time is None
    assert node.run_logger is None
    assert not list(tmp_path.glob("*.csv"))
    node.complete_scene_preparation()
    assert node.publish_valid_command()
    assert node.experiment_sample_time == 0.0
    node.write_sample()
    first_logger = node.run_logger
    assert node.tick(1.21)
    assert node.publish_valid_command()
    node.write_sample()
    node.tick(1.3, rb=False)
    assert first_logger._file.closed
    with first_logger.path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 2
    assert rows[0]["phase"] == "RUNNING"
    assert float(rows[0]["experiment_time_sec"]) == 0.0
    assert float(rows[1]["experiment_time_sec"]) == pytest.approx(0.1)
    assert not node.tick(1.4)
    assert node.tick(2.41)
    assert len(node.scenarios) == 2
    assert node.publish_valid_command()
    node.write_sample()
    assert node.run_logger.path != first_logger.path
    assert node.run_logger.sample_index == 1
    node.close_experiment()


@pytest.mark.parametrize("measured_speed", [1.9, 1.95, 2.0, 2.1])
def test_two_mps_run_up_and_hold_do_not_create_scene_or_csv(node, experiment, tmp_path, measured_speed):
    node.virtual_reference_speed = 2.0
    node.setup_experiment(experiment.__name__.split(".")[0].upper(), 2, 6.0, 3.0)
    assert node.startup_gate.target_speed == 2.0
    assert node.startup_gate.acceleration == 3.0
    assert node.startup_gate.speed_tolerance == 0.1
    assert any("[1.900, 2.100] m/s" in message for message in node.messages)
    for step in range(8):
        assert not node.tick(step * 0.1, speed=min(1.8, step * 0.2))
        assert node.commands[-1][0] == pytest.approx(min(2.0, step * 0.3))
        assert node.commands[-1][1] == 0.0
        assert not node.scenarios
        assert not list(tmp_path.glob("*.csv"))
    assert not node.tick(0.8, speed=measured_speed)
    assert not node.tick(1.79, speed=measured_speed)
    assert not node.scenarios
    assert not list(tmp_path.glob("*.csv"))
    assert node.tick(1.81, speed=measured_speed)
    assert node.scenarios[0][2] == measured_speed
    assert node.experiment_start_time is None
    assert node.run_logger is None
    assert node.publish_controller_command(SimpleNamespace(
        header=SimpleNamespace(stamp=None),
        drive=SimpleNamespace(speed=2.0, steering_angle=0.0),
    ))
    reference = np.zeros((4, 3))
    reference[2] = 2.0
    node.write_run_log(
        status="ok", timings={}, state=np.array([1.81, 2.0, measured_speed, 0.4]),
        reference=reference, predicted_states=reference,
        predicted_controls=np.zeros((2, 2)), command_acceleration=0.0,
        command_steering=0.0, command_speed=2.0,
    )
    with node.run_logger.path.open(newline="") as stream:
        row = next(csv.DictReader(stream))
    assert row["experiment_time_sec"] == "0.0"
    assert float(row["state_v"]) == measured_speed
    assert float(row["reference_0_v"]) == 2.0
    assert float(row["command_speed"]) == 2.0
    node.close_experiment()


def test_node_passes_configured_speed_tolerance_to_startup_gate(node, experiment):
    node.virtual_reference_speed = 2.0
    node.parameters["startup_speed_tolerance"] = 0.2
    node.setup_experiment(experiment.__name__.split(".")[0].upper(), 2, 6.0, 3.0)
    assert node.startup_gate.speed_tolerance == 0.2
    assert not node.tick(0.0, speed=2.15)
    assert node.startup_gate.phase == "STABILIZING"
    assert node.commands[-1] == (2.0, 0.0)
    assert node.tick(1.01, speed=2.15)
    assert node.scenarios[0][2] == 2.15
    assert node.virtual_reference_speed == 2.0
    node.close_experiment()


def test_speed_band_follows_startup_target_not_different_tracking_target(node, experiment):
    node.virtual_reference_speed = 2.0
    node.parameters["startup_speed"] = 1.0
    node.setup_experiment(experiment.__name__.split(".")[0].upper(), 2, 6.0, 3.0)
    assert node.startup_gate.target_speed == 1.0
    assert not node.tick(0.0, speed=1.1)
    assert node.startup_gate.phase == "STABILIZING"
    assert node.commands[-1] == (1.0, 0.0)
    assert node.tick(1.01, speed=1.1)
    assert node.virtual_reference_speed == 2.0
    node.close_experiment()


def test_boost_and_return_to_target_are_excluded_from_the_experiment(node, tmp_path):
    assert not node.tick(0.0, speed=0.0)
    assert node.startup_gate.phase == "BOOSTING"
    assert node.commands[-1] == (1.0, 0.0)
    assert not node.tick(0.1, speed=0.21)
    assert node.commands[-1] == (1.0, 0.0)
    assert node.startup_gate.phase == "BOOSTING"
    assert not node.tick(0.2, speed=0.6)
    assert node.startup_gate.phase == "STABILIZING"
    assert not node.tick(1.19, speed=0.6)
    assert not node.scenarios
    assert not list(tmp_path.glob("*.csv"))
    assert node.tick(1.21, speed=0.6)
    assert node.experiment_start_time is None
    assert node.publish_valid_command()
    node.write_sample()
    with node.run_logger.path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 1
    assert rows[0]["phase"] == "RUNNING"
    assert rows[0]["experiment_time_sec"] == "0.0"
    node.close_experiment()


def test_boost_and_settling_are_excluded_from_scene_and_experiment_log(node, tmp_path):
    assert not node.tick(0.0, speed=0.0)
    assert node.startup_gate.phase == "BOOSTING"
    assert node.commands[-1] == (1.0, 0.0)
    assert not node.tick(0.2, speed=0.21)
    assert node.commands[-1] == (1.0, 0.0)
    assert node.startup_gate.phase == "BOOSTING"
    assert not node.tick(0.3, speed=0.6)
    assert not node.tick(1.29, speed=0.6)
    assert not node.scenarios
    assert not list(tmp_path.glob("*.csv"))
    assert node.tick(1.31, speed=0.6)
    assert len(node.scenarios) == 1
    assert node.experiment_start_time is None
    node.complete_scene_preparation()
    assert node.publish_valid_command()
    node.write_sample()
    with node.run_logger.path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 1
    assert rows[0]["experiment_time_sec"] == "0.0"
    assert rows[0]["phase"] == "RUNNING"
    node.close_experiment()


def test_default_boost_continues_past_old_limits_until_target_then_settles(node, tmp_path):
    node.tick(0.0, speed=0.0)
    for now in (1.0, 5.0, 16.0, 30.0):
        assert not node.tick(now, speed=0.1)
        assert node.startup_gate.phase == "BOOSTING"
        assert node.commands[-1] == (1.0, 0.0)
    assert not node.scenarios
    assert not list(tmp_path.glob("*.csv"))
    assert not node.tick(30.1, speed=0.6)
    assert node.commands[-1] == (0.6, 0.0)
    assert node.startup_gate.phase == "STABILIZING"
    assert not node.tick(31.09, speed=0.6)
    assert node.tick(31.11, speed=0.6)
    assert len(node.scenarios) == 1
    assert node.experiment_start_time is None
    assert node.publish_valid_command()
    node.write_sample()
    with node.run_logger.path.open(newline="") as stream:
        first = next(csv.DictReader(stream))
    assert first["experiment_time_sec"] == "0.0"
    node.close_experiment()


@pytest.mark.parametrize("manual_speed", [0.3, 0.6, 0.9])
def test_manual_run_up_waits_for_rb_and_settles_at_target_before_scene(
    node, tmp_path, manual_speed,
):
    assert not node.tick(0.0, speed=manual_speed, rb=False, lb=True)
    assert not node.tick(1.0, speed=manual_speed, rb=True, lb=True)
    assert node.startup_gate.phase == "WAITING"
    assert not node.scenarios
    assert not node.tick(1.1, speed=manual_speed, rb=True, lb=False)
    if manual_speed < 0.6:
        assert node.commands[-1] == (1.0, 0.0)
        assert node.startup_gate.phase == "BOOSTING"
    else:
        assert node.commands[-1] == (0.6, 0.0)
        if manual_speed > 0.6:
            assert node.startup_gate.stable_since is None
    node.tick(1.2, speed=0.6)
    stable_since = node.startup_gate.stable_since
    assert not node.tick(stable_since + 0.99, speed=0.6)
    assert not node.scenarios
    assert not list(tmp_path.glob("*.csv"))
    assert node.tick(stable_since + 1.01, speed=0.6)
    np.testing.assert_allclose(node.scenarios[0][2], 0.6)
    assert node.experiment_start_time is None
    assert node.publish_valid_command()
    node.write_sample()
    assert node.run_logger.sample_index == 1
    node.close_experiment()


def test_scene_is_created_despite_speed_oscillation_after_reaching_target(node, tmp_path):
    assert not node.tick(0.0, speed=0.0)
    assert not node.tick(0.2, speed=0.6)
    assert not node.tick(0.5, speed=0.75)
    assert not node.tick(0.8, speed=0.4)
    assert not node.tick(1.19, speed=0.7)
    assert not node.scenarios
    assert not list(tmp_path.glob("*.csv"))
    assert node.tick(1.21, speed=0.67)
    assert len(node.scenarios) == 1
    np.testing.assert_allclose(node.scenarios[0][2], 0.67)
    assert node.publish_valid_command()
    node.write_sample()
    with node.run_logger.path.open(newline="") as stream:
        first = next(csv.DictReader(stream))
    assert first["experiment_time_sec"] == "0.0"
    node.close_experiment()


@pytest.mark.parametrize("parameter", ["startup_timeout", "boost_duration"])
@pytest.mark.parametrize("invalid", [-1.0, float("inf"), float("nan")])
def test_optional_duration_limits_reject_invalid_values(experiment, parameter, invalid):
    with pytest.raises(ValueError, match="duration limits"):
        experiment.StartupGate(target_speed=0.6, **{parameter: invalid})


def test_boost_speed_cannot_exceed_the_vehicle_limit(node):
    node.parameters["startup_boost_speed"] = 6.1
    with pytest.raises(ValueError, match="vehicle speed limit"):
        node.setup_experiment("RPC", 2, 6.0, 3.0)


def test_lb_override_ends_logging_and_resets_settling(node):
    node.tick(0.0)
    assert node.tick(2.01)
    node.publish_valid_command()
    node.write_sample()
    logger = node.run_logger
    assert not node.tick(2.1, lb=True)
    assert logger._file.closed
    assert node.commands[-1] == (0.0, 0.0)
    assert node.startup_gate.phase == "WAITING"
    assert not node.tick(2.2)
    assert len(node.scenarios) == 1
    node.close_experiment()


@pytest.mark.parametrize("lost_stream", ["joy", "odometry"])
def test_stale_input_prevents_qualification(node, tmp_path, lost_stream):
    node.tick(0.0)
    assert not node.tick(0.31, **{lost_stream: False})
    assert node.startup_gate.phase == "ABORTED"
    assert not node.tick(2.0)
    assert not node.scenarios
    assert not list(tmp_path.glob("*.csv"))


def test_log_open_failure_aborts_immediately_after_first_publication(node, experiment, monkeypatch):
    def fail_open(*args, **kwargs):
        raise OSError("disk unavailable")

    monkeypatch.setattr(experiment, "RunCsvLogger", fail_open)
    node.tick(0.0)
    assert node.tick(2.01)
    assert node.publish_valid_command()
    node.write_sample()
    assert node.startup_gate.phase == "ABORTED"
    assert len(node.scenarios) == 1
    assert node.run_logger is None
    assert node.commands[-1] == (0.0, 0.0)


def test_recording_can_be_disabled_without_skipping_settling(node, tmp_path):
    node.parameters["save_run_data"] = False
    assert not node.tick(0.0)
    assert node.tick(2.01)
    assert node.publish_valid_command()
    node.write_sample()
    assert len(node.scenarios) == 1
    assert not list(tmp_path.glob("*.csv"))
    node.close_experiment()


def test_time_zero_is_publication_not_scene_generation_or_csv_creation(
    node, experiment, tmp_path, monkeypatch,
):
    node.tick(0.0)
    assert node.tick(2.01)
    assert node.startup_gate.phase == "PREPARING"
    assert node.experiment_start_time is None
    assert not list(tmp_path.glob("*.csv"))
    node.clock[0] += 0.02
    node.complete_scene_preparation()
    node.clock[0] += 0.04
    node.publication_delay = 0.003
    assert node.publish_valid_command()
    published_at = node.publications[-1][0]
    assert node.experiment_start_time == published_at
    assert node.experiment_sample_time == 0.0
    assert node.first_command_latency_ms == pytest.approx(63.0)
    assert node.scene_preparation_ms == pytest.approx(20.0)
    assert not list(tmp_path.glob("*.csv"))

    original_logger = experiment.RunCsvLogger

    class SlowLogger(original_logger):
        def __init__(self, *args, **kwargs):
            node.clock[0] += 0.7  # Simulate slow filesystem initialization.
            super().__init__(*args, **kwargs)

    monkeypatch.setattr(experiment, "RunCsvLogger", SlowLogger)
    node.write_sample()
    assert node.experiment_start_time == published_at
    with node.run_logger.path.open(newline="") as stream:
        first = next(csv.DictReader(stream))
    assert float(first["experiment_time_sec"]) == 0.0
    assert float(first["ros_time_sec"]) == pytest.approx(published_at)
    assert float(first["reference_time_sec"]) == 0.0
    assert float(first["scene_preparation_ms"]) == pytest.approx(20.0)
    assert float(first["first_command_latency_ms"]) == pytest.approx(63.0)

    node.tick(3.0)
    node.clock[0] += 0.02
    assert node.publish_valid_command()
    node.write_sample()
    with node.run_logger.path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert float(rows[1]["reference_time_sec"]) == pytest.approx(3.0 - published_at)
    assert float(rows[1]["experiment_time_sec"]) == pytest.approx(3.023 - published_at)
    node.close_experiment()


def test_first_publication_failure_creates_no_experiment_file(node, tmp_path):
    node.tick(0.0)
    node.tick(2.01)

    def fail_publish(message):
        raise RuntimeError("transport unavailable")

    node._experiment_drive_publisher.publish = fail_publish
    assert not node.publish_valid_command()
    node.write_sample()
    assert node.experiment_start_time is None
    assert node.startup_gate.phase == "ABORTED"
    assert not list(tmp_path.glob("*.csv"))


def test_preparation_timeout_does_not_publish_a_stale_first_command(node, tmp_path):
    node.tick(0.0)
    node.tick(2.01)
    node.clock[0] += 0.31
    assert not node.publish_valid_command()
    assert not node.publications
    assert not list(tmp_path.glob("*.csv"))
    assert node.experiment_start_time is None
    assert node.startup_gate.phase == "ABORTED"


def test_experiment_modules_stay_identical():
    rpc_module = importlib.import_module("rpc.experiment")
    mpc_module = pytest.importorskip("mpc.experiment")
    from pathlib import Path

    assert Path(rpc_module.__file__).read_bytes() == Path(mpc_module.__file__).read_bytes()
    dpc_module = pytest.importorskip("dpc.experiment")
    assert Path(rpc_module.__file__).read_bytes() == Path(dpc_module.__file__).read_bytes()


@pytest.mark.parametrize("reference_speed", [0.6, 2.0])
def test_real_controller_callbacks_gate_scene_solve_and_csv(node, experiment, tmp_path, reference_speed):
    """Execute the real callbacks with fake transport and control backends."""
    import ast
    import math
    from pathlib import Path
    import time
    from types import MethodType

    from rpc.dynamics import (
        VehicleLimits, clip_control, make_tracking_features, rollout_policy,
    )

    package = experiment.__name__.split(".")[0]
    node.virtual_reference_speed = reference_speed
    node.setup_experiment(package.upper(), 2, 6.0, 3.0)
    source = Path(experiment.__file__).parents[1] / "scripts" / (package + "_node.py")
    tree = ast.parse(source.read_text(encoding="utf-8"))
    controller_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == package.upper()
    )
    methods = {
        "pose_callback", "control_callback", "start_experiment_scenario",
        "init_virtual_road", "initialize_virtual_road", "virtual_point",
        "virtual_reference_trajectory", "calc_virtual_ref_trajectory",
        "state_from_odometry",
        "warmup_controller",
        "filter_control", "command_period",
    }
    controller_class.bases = []
    controller_class.body = [
        item for item in controller_class.body
        if isinstance(item, ast.FunctionDef) and item.name in methods
    ]
    fake_message = lambda: SimpleNamespace(
        header=SimpleNamespace(stamp=None),
        drive=SimpleNamespace(speed=0.0, steering_angle=0.0),
    )
    scope = {
        "np": np, "math": math, "time": time, "State": SimpleNamespace,
        "AckermannDriveStamped": fake_message,
        "clip_control": clip_control, "make_tracking_features": make_tracking_features,
        "rollout_policy": rollout_policy,
        "make_warmup_inputs": experiment.make_warmup_inputs,
    }
    if package == "dpc":
        from dpc.dynamics import acceleration_to_speed_command, rollout_sequence
        scope.update(rollout_sequence=rollout_sequence,
                     acceleration_to_speed_command=acceleration_to_speed_command)
    module = ast.Module(body=[ast.parse("from __future__ import annotations").body[0],
                              controller_class], type_ignores=[])
    exec(compile(module, str(source), "exec"), scope)
    extracted = scope[package.upper()]
    for name in methods:
        if hasattr(extracted, name):
            function = getattr(extracted, name)
            setattr(node, name, function if name == "state_from_odometry"
                    else MethodType(function, node))

    node._experiment_prefix = package.upper()
    node.virtual_road_mode = True
    node.virtual_origin = None
    node.virtual_road_initialized = False
    node.virtual_lane_width = 0.3
    node.virtual_lane_change_delay = 2.0
    node.latest_odometry = None
    node.latest_odom_msg = None
    node.oa = None
    node.odelta_v = None
    node.last_solver_time_ms = 0.2
    node.ref_goal_points_data = None
    node.reference_points = None
    node.reference_trajectory_publisher = object()
    node.predicted_trajectory_publisher = object()
    node.fail_backend = False
    backend_calls = []

    def act(features):
        if node.fail_backend:
            raise RuntimeError("simulated inference failure")
        backend_calls.append("inference")
        return np.array([0.5, 0.02]) if package == "dpc" else np.zeros(2)

    def solve(reference, state, *args):
        if node.fail_backend:
            raise RuntimeError("simulated solver failure")
        backend_calls.append("solve")
        return (np.zeros(2), np.zeros(2), reference[0], reference[1],
                reference[3], reference[2], reference)

    node.controller = SimpleNamespace(
        horizon=2, model_dt=0.2,
        vehicle=VehicleLimits(0.33, 0.0, 6.0, 3.0, 0.4189), act=act,
        predict_sequence=lambda features: np.repeat(act(features)[:, None], 2, axis=1),
    )
    node.config = SimpleNamespace(NXK=4, TK=2, DTK=0.2, MIN_SPEED=0.0, MAX_SPEED=6.0)
    node.linear_mpc_control = solve
    publisher = node._experiment_drive_publisher
    node.drive_publisher = node.drive_pub_ = publisher
    node.drive_msg_ = fake_message()
    for name in ("publish_virtual_road", "publish_reference_target", "publish_trajectory",
                 "viz_virtual_road", "viz_ref_target", "viz_rej_traj", "viz_opt_traj"):
        setattr(node, name, lambda *args, **kwargs: None)

    node.parameters["warmup_iterations"] = 3
    node.warmup_controller()
    assert len(backend_calls) == (6 if package == "rpc" else 3)
    assert node.virtual_origin is None
    assert node.experiment_start_time is None
    assert not node.publications
    assert not list(tmp_path.glob("*.csv"))
    backend_calls.clear()

    def cycle(now, x_position, rb=True):
        node.clock[0] = now
        node.experiment_joy_callback(SimpleNamespace(buttons=[0, 0, 0, 0, 0, int(rb)]))
        message = SimpleNamespace(
            pose=SimpleNamespace(pose=SimpleNamespace(
                position=SimpleNamespace(x=x_position, y=20.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(0.2), w=math.cos(0.2)),
            )),
            twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=reference_speed))),
        )
        node.pose_callback(message)
        node.control_callback()

    cycle(0.0, 0.0, rb=False)
    cycle(0.1, 1.0)
    cycle(1.09, 9.0)
    assert node.virtual_origin is None
    assert not backend_calls
    assert not list(tmp_path.glob("*.csv"))

    cycle(1.11, 10.0)
    np.testing.assert_allclose(node.virtual_origin, [10.0, 20.0])
    assert node.virtual_yaw == pytest.approx(0.4)
    assert backend_calls
    first_path = node.run_logger.path
    with first_path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 1
    assert rows[0]["experiment_time_sec"] == "0.0"
    assert rows[0]["reference_0_y"] == "20.0"
    assert rows[0]["state_x"] == "10.0"
    assert float(rows[0]["state_v"]) == reference_speed
    assert float(rows[0]["reference_0_v"]) == reference_speed
    if package == "dpc":
        # A single inferred sequence supplies the command and the whole rollout.
        assert backend_calls == ["inference"]
        assert float(rows[0]["command_speed"]) == pytest.approx(reference_speed + 0.05)
        assert float(rows[0]["predicted_1_v"]) == pytest.approx(reference_speed + 0.1)
        assert float(rows[0]["predicted_control_0_acceleration"]) == pytest.approx(0.5)

    cycle(2.2, 10.1, rb=False)
    assert node.run_logger is None
    cycle(3.0, 30.0)
    cycle(5.01, 50.0)
    np.testing.assert_allclose(node.virtual_origin, [50.0, 20.0])
    assert node.run_logger.path != first_path
    assert node.run_logger.sample_index == 1
    node.close_experiment()

    published_count = len(node.publications)
    node.fail_backend = True
    cycle(6.0, 60.0)
    cycle(8.01, 80.0)
    assert node.startup_gate.phase == "ABORTED"
    assert node.experiment_start_time is None
    assert node.run_logger is None
    assert len(node.publications) == published_count
    assert len(list(tmp_path.glob("*.csv"))) == 2
