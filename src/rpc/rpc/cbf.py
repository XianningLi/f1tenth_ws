"""Road-frame CBFs for the checkpoint's rear-axle kinematic bicycle.

State [X,Y,v,psi], optimization variable [a,q] with q=tan(delta).
No ROS or external QP solver dependency. Infeasibility is never softened.
"""
from dataclasses import dataclass
import itertools
import math

import numpy as np


@dataclass(frozen=True)
class CBFConfig:
    mode: str = "M"
    tau: float = 1.0
    buffer: float = 0.5
    lateral_radius: float = 0.45
    gamma: float = 0.5
    rho: float = 0.0
    steering_weight: float = 100.0
    body_rear: float = -0.12
    body_front: float = 0.39
    body_half_width: float = 0.15
    clearance: float = 0.001

    def __post_init__(self):
        if self.mode not in {"R", "E", "M", "None"}:
            raise ValueError("cbf_mode must be R, E, M or None")
        values = [v for v in vars(self).values() if isinstance(v, (int, float))]
        if not np.isfinite(values).all():
            raise ValueError("CBF parameters must be finite")
        if min(self.tau, self.buffer, self.lateral_radius, self.gamma,
               self.steering_weight, self.body_half_width) <= 0:
            raise ValueError("CBF scales and weights must be positive")
        if self.rho < 0 or self.clearance < 0 or self.body_rear >= self.body_front:
            raise ValueError("Invalid tightening or body envelope")


def project_2d(nominal, A, b, weights=(1.0, 100.0)):
    """Exact weighted projection onto A u <= b; return None if infeasible."""
    nominal, A, b, weights = map(lambda v: np.asarray(v, dtype=float),
                                  (nominal, A, b, weights))
    if nominal.shape != (2,) or A.ndim != 2 or A.shape != (len(b), 2):
        raise ValueError("Invalid QP dimensions")
    if weights.shape != (2,) or np.any(weights <= 0):
        raise ValueError("Invalid QP weights")
    if not all(np.isfinite(v).all() for v in (nominal, A, b, weights)):
        raise ValueError("Nonfinite QP input")
    scale = np.sqrt(weights)
    C, z = A / scale, nominal * scale
    candidates = [z]
    for row, bound in zip(C, b):
        norm = row @ row
        if norm > 1e-24:
            candidates.append(z - row * ((row @ z - bound) / norm))
    for i, j in itertools.combinations(range(len(b)), 2):
        pair = C[[i, j]]
        if abs(np.linalg.det(pair)) > 1e-14:
            candidates.append(np.linalg.solve(pair, b[[i, j]]))
    feasible = [p for p in candidates if np.all(A @ (p / scale) <= b + 1e-9)]
    if not feasible:
        return None
    return min(feasible, key=lambda p: np.sum((p - z) ** 2)) / scale


def barrier_row(state, traffic, kind, config, wheelbase):
    """Return h,A,b,D with hdot + gamma*h >= rho iff A@[a,q] <= b.

    traffic=[Xj,Yj,Vj]; straight constant-speed traffic in the road frame.
    """
    x, y, v, psi = state
    xj, yj, vj = traffic
    if not np.isfinite([*state, *traffic, wheelbase]).all() or v < 0 or wheelbase <= 0:
        raise ValueError("Invalid state or vehicle model")
    vx, vy = v * math.cos(psi), v * math.sin(psi)
    dx, dy = xj - x, yj - y
    D = config.tau * vx + config.buffer
    if D <= 1e-6:
        raise ValueError("CBF domain requires tau*V_X+buffer > 0")
    if kind == "R":
        h = dx - config.tau * v - config.buffer
        return h, np.array([config.tau, 0.0]), vj - vx + config.gamma*h - config.rho, D
    if kind != "E":
        raise ValueError("Unknown barrier kind")
    h = dx**2/D**2 + dy**2/config.lateral_radius**2 - 1
    # V_X_dot = cos(psi)*a - v^2*sin(psi)/L * tan(delta).
    factor = 2 * config.tau * dx**2 / D**3
    A = factor * np.array([math.cos(psi), -v*v*math.sin(psi)/wheelbase])
    b = (2*dx/D**2*(vj-vx) - 2*dy/config.lateral_radius**2*vy
         + config.gamma*h - config.rho)
    return h, A, b, D


def body_clearance(state, lane_width, config):
    """Minimum body-corner Y minus the lane divider (rear-axle origin)."""
    _, y, _, psi = state
    return min(y + xk*math.sin(psi) + yk*math.cos(psi)
               for xk in (config.body_rear, config.body_front)
               for yk in (-config.body_half_width, config.body_half_width)) - lane_width/2


class SafetyFilter:
    def __init__(self, config, vehicle, period, lane_width):
        if not math.isfinite(period) or period <= 0 or not math.isfinite(lane_width) or lane_width <= 0:
            raise ValueError("Invalid period or lane width")
        self.config, self.vehicle = config, vehicle
        self.period, self.lane_width = period, lane_width
        self.released = False
        self.last = {}

    def apply(self, state, nominal, traffic):
        c, v = self.config, self.vehicle
        self.last = {"status": "failed", "mode": c.mode}
        state, nominal, traffic = map(lambda x: np.asarray(x, dtype=float), (state, nominal, traffic))
        if state.shape != (4,) or nominal.shape != (2,) or traffic.shape != (2, 3):
            raise ValueError("Expected state (4,), nominal (2,), traffic (2,3)")
        if not all(np.isfinite(x).all() for x in (state, nominal, traffic)):
            raise ValueError("Nonfinite filter input")
        clearance = body_clearance(state, self.lane_width, c)
        self.released |= clearance > c.clearance
        rows, bounds, details = [], [], []
        for name, other in zip(("LC", "LT"), traffic):
            kind = "R" if c.mode == "R" or (c.mode == "M" and name == "LT") else "E"
            h, A, b, D = barrier_row(state, other, kind, c, v.wheelbase)
            active = c.mode != "None" and not (name == "LC" and self.released)
            details.append(dict(name=name, kind=kind, h=float(h), active=active,
                                A=A.tolist(), b=float(b), D=float(D)))
            if active:
                rows.append(A)
                bounds.append(b)
        # Keep the speed command inside limits without clipping after projection.
        amin = max(-v.max_accel, (v.min_speed-state[2])/self.period)
        amax = min(v.max_accel, (v.max_speed-state[2])/self.period)
        qmax = math.tan(v.max_steer)
        rows.extend([[1, 0], [-1, 0], [0, 1], [0, -1]])
        bounds.extend([amax, -amin, qmax, qmax])
        A, b = np.asarray(rows), np.asarray(bounds)
        nominal_q = np.array([nominal[0], math.tan(nominal[1])])
        result = (nominal_q if c.mode == "None" else
                  project_2d(nominal_q, A, b, (1, c.steering_weight)))
        self.last = dict(status="infeasible" if result is None else "ok", mode=c.mode,
                         released=bool(self.released), clearance=float(clearance),
                         nominal=np.asarray(nominal).tolist(), barriers=details)
        if result is None:
            raise RuntimeError("CBF QP infeasible")
        control = np.array([result[0], math.atan(result[1])])
        self.last.update(control=control.tolist(), max_residual=float(np.max(A@result-b)),
                         intervention=float(np.linalg.norm(control-nominal)))
        return control


def unsafe_polygon(state, traffic, kind, config, extent=20.0):
    """Same h<0 boundary as the controller; R half-plane clipped for display."""
    xj, yj, _ = traffic
    if kind == "R":
        boundary = xj - config.tau*state[2] - config.buffer
        return np.array([[boundary, yj-extent], [boundary+extent, yj-extent],
                         [boundary+extent, yj+extent], [boundary, yj+extent]])
    D = config.tau*state[2]*math.cos(state[3]) + config.buffer
    theta = np.linspace(0, 2*math.pi, 97)[:-1]
    return np.column_stack((xj+D*np.cos(theta), yj+config.lateral_radius*np.sin(theta)))
