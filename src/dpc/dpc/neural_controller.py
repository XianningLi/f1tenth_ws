"""Load the supplied DPC checkpoint without importing training or solver code."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from .dynamics import VehicleLimits


FEATURE_LAYOUT = ["x_relative", "y_error", "speed", "yaw", "y_reference_relative", "speed_reference"]


class NeuralController:
    def __init__(self, checkpoint_path, device="cpu", cpu_threads=1):
        try:
            import torch
        except ImportError as exc:
            raise RuntimeError("PyTorch is required by dpc_node; use a build compatible with this computer") from exc
        if int(cpu_threads) != cpu_threads or cpu_threads < 1:
            raise ValueError("cpu_threads must be a positive integer")
        torch.set_num_threads(int(cpu_threads))
        self._torch = torch
        if device == "auto":
            device = "cuda" if torch.cuda.is_available() else "cpu"
        self.device = torch.device(device)
        path = Path(checkpoint_path).expanduser()
        if not path.is_file():
            raise FileNotFoundError("DPC checkpoint not found: " + str(path))
        # weights_only rejects arbitrary checkpoint pickle globals. No unsafe fallback.
        checkpoint = torch.load(str(path), map_location=self.device, weights_only=True)
        if not isinstance(checkpoint, dict) or checkpoint.get("method") != "dpc":
            raise ValueError("Expected a DPC sequence checkpoint with method='dpc'")
        if list(checkpoint.get("feature_layout", [])) != FEATURE_LAYOUT:
            raise ValueError("DPC checkpoint feature layout does not match the deployment interface")
        self.method = "dpc"
        vehicle = checkpoint["vehicle"]
        self.vehicle = VehicleLimits(**{key: float(vehicle[key]) for key in (
            "wheelbase", "min_speed", "max_speed", "max_accel", "max_steer")})
        config = checkpoint["mpc"]
        self.horizon = int(config["horizon"])
        self.model_dt = float(config["model_dt"])
        self.control_period = float(config["control_period"])
        if self.horizon < 1 or not math.isfinite(self.model_dt) or self.model_dt <= 0:
            raise ValueError("Invalid DPC horizon or prediction model_dt")
        if not math.isfinite(self.control_period) or self.control_period <= 0:
            raise ValueError("Invalid DPC checkpoint control_period")
        hidden_size = int(checkpoint["training"]["hidden_size"])
        if hidden_size < 1:
            raise ValueError("DPC hidden_size must be positive")
        self.model = self._build_model(hidden_size)
        self.model.load_state_dict(checkpoint["model_state"], strict=True)
        self.model.to(self.device)
        self.model.eval()

    def _build_model(self, hidden_size):
        torch = self._torch
        nn = torch.nn
        horizon = self.horizon
        vehicle = self.vehicle

        class MLP(nn.Module):
            def __init__(self):
                super().__init__()
                self.layers = nn.Sequential(
                    nn.Linear(6, hidden_size), nn.GELU(),
                    nn.Linear(hidden_size, hidden_size), nn.GELU(),
                    nn.Linear(hidden_size, hidden_size), nn.GELU(),
                    nn.Linear(hidden_size, 2 * horizon),
                )

            def forward(self, features):
                return self.layers(features)

        class DirectSequencePolicy(nn.Module):
            def __init__(self):
                super().__init__()
                self.network = MLP()

            def forward(self, features):
                raw = self.network(features).reshape(-1, horizon, 2)
                bounded = torch.tanh(raw)
                return torch.stack((bounded[..., 0] * vehicle.max_accel,
                                    bounded[..., 1] * vehicle.max_steer), dim=-1)

        return DirectSequencePolicy()

    def predict_sequence(self, features):
        """One network evaluation returns the full [2, horizon] bounded sequence."""
        features = np.asarray(features, dtype=np.float32)
        if features.shape != (6,) or not np.isfinite(features).all():
            raise ValueError("DPC features must contain six finite values")
        for speed in features[[2, 5]]:
            if not self.vehicle.min_speed <= speed <= self.vehicle.max_speed:
                raise ValueError("Measured and reference speeds must stay within the checkpoint limits")
        tensor = self._torch.from_numpy(features).unsqueeze(0).to(self.device)
        with self._torch.inference_mode():
            result = self.model(tensor).squeeze(0).detach().cpu().numpy().T.astype(float, copy=False)
        if result.shape != (2, self.horizon) or not np.isfinite(result).all():
            raise RuntimeError("DPC returned an invalid control sequence")
        return result

    def act(self, features):
        """Convenience API: use predict_sequence once when rollout is also needed."""
        return self.predict_sequence(features)[:, 0].copy()
