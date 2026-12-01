"""SI-unit feature conversion and open-loop DPC sequence rollout."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class VehicleLimits:
    wheelbase: float
    min_speed: float
    max_speed: float
    max_accel: float
    max_steer: float

    def __post_init__(self):
        values = [self.wheelbase, self.min_speed, self.max_speed, self.max_accel, self.max_steer]
        if not np.isfinite(values).all():
            raise ValueError("Vehicle limits must be finite")
        if self.wheelbase <= 0 or not 0 <= self.min_speed < self.max_speed:
            raise ValueError("Invalid wheelbase or speed limits")
        if self.max_accel <= 0 or not 0 < self.max_steer < math.pi / 2:
            raise ValueError("Invalid acceleration or steering limits")


def wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def make_tracking_features(state, reference_state):
    """Map poses to [0, lateral_error, speed, heading_error, 0, speed_ref]."""
    state = np.asarray(state, dtype=float)
    reference = np.asarray(reference_state, dtype=float)
    if state.shape != (4,) or reference.shape != (4,):
        raise ValueError("State and reference must each have shape (4,)")
    if not np.isfinite(state).all() or not np.isfinite(reference).all():
        raise ValueError("State and reference must be finite")
    dx, dy = state[:2] - reference[:2]
    yaw = reference[3]
    lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return np.array([0.0, lateral, state[2], wrap_angle(state[3] - yaw), 0.0, reference[2]],
                    dtype=np.float32)


def clip_control(control, vehicle):
    control = np.asarray(control, dtype=float)
    if control.shape != (2,) or not np.isfinite(control).all():
        raise ValueError("Control must have two finite values [acceleration, steering]")
    return np.clip(control, [-vehicle.max_accel, -vehicle.max_steer],
                   [vehicle.max_accel, vehicle.max_steer])


def acceleration_to_speed_command(speed, acceleration, command_dt, vehicle):
    """Use the command period, not the prediction model's separate step size."""
    if not np.isfinite([speed, acceleration, command_dt]).all() or command_dt <= 0:
        raise ValueError("Speed, acceleration and positive command_dt must be finite")
    return float(np.clip(speed + acceleration * command_dt, vehicle.min_speed, vehicle.max_speed))


def kinematic_step(state, control, dt, vehicle):
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Model dt must be finite and positive")
    state = np.asarray(state, dtype=float)
    if state.shape != (4,) or not np.isfinite(state).all():
        raise ValueError("State must have four finite values [x, y, speed, yaw]")
    acceleration, steering = clip_control(control, vehicle)
    x, y, speed, yaw = state
    return np.array([
        x + dt * speed * math.cos(yaw),
        y + dt * speed * math.sin(yaw),
        np.clip(speed + dt * acceleration, vehicle.min_speed, vehicle.max_speed),
        wrap_angle(yaw + dt * speed / vehicle.wheelbase * math.tan(steering)),
    ], dtype=float)


def rollout_sequence(initial_state, control_sequence, dt, vehicle):
    """Propagate one already-inferred sequence, with no further network calls.

    Input/output control layout is [2, horizon], and states are [4, horizon+1].
    """
    controls = np.asarray(control_sequence, dtype=float)
    state = np.asarray(initial_state, dtype=float)
    if controls.ndim != 2 or controls.shape[0] != 2 or controls.shape[1] < 1:
        raise ValueError("Control sequence must have shape (2, positive horizon)")
    if not np.isfinite(controls).all() or state.shape != (4,) or not np.isfinite(state).all():
        raise ValueError("Initial state and control sequence must be finite")
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Model dt must be finite and positive")
    states = np.empty((4, controls.shape[1] + 1))
    applied = np.empty_like(controls)
    states[:, 0] = state
    for step in range(controls.shape[1]):
        applied[:, step] = clip_control(controls[:, step], vehicle)
        states[:, step + 1] = kinematic_step(states[:, step], applied[:, step], dt, vehicle)
    return states, applied
