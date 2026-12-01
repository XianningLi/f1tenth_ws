#!/usr/bin/env python3
"""Check the DPC deployment on the selected device without driving the car."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from dpc.dynamics import acceleration_to_speed_command, make_tracking_features, rollout_sequence
from dpc.neural_controller import NeuralController


def main():
    try:
        from ament_index_python.packages import get_package_share_directory
        root = Path(get_package_share_directory("dpc"))
    except (ImportError, LookupError):
        root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=root / "models" / "dpc.pt")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--samples", type=Path, default=(root / "models" / "inference_samples.json"
                        if (root / "models" / "inference_samples.json").is_file()
                        else root / "test" / "inference_samples.json"))
    args = parser.parse_args()
    controller = NeuralController(args.model, device=args.device)
    samples = json.loads(args.samples.read_text(encoding="utf-8"))
    maximum_error = 0.0
    for sample in samples["samples"]:
        state = np.asarray(sample["state"], dtype=float)
        reference = np.array([state[0], sample["y_ref"], sample["v_ref"], 0.0])
        sequence = controller.predict_sequence(make_tracking_features(state, reference))
        actual = sequence[:, 0]
        expected = np.asarray(sample["expected_control"])
        np.testing.assert_allclose(actual, expected, rtol=samples["relative_tolerance"],
                                   atol=samples["absolute_tolerance"])
        states, controls = rollout_sequence(state, sequence, controller.model_dt, controller.vehicle)
        assert states.shape == (4, controller.horizon + 1)
        np.testing.assert_allclose(controls, sequence)
        assert np.isfinite(states).all()
        maximum_error = max(maximum_error, float(np.abs(actual - expected).max()))
    assert np.isclose(acceleration_to_speed_command(2.0, 1.0, 0.1, controller.vehicle), 2.1)
    print(json.dumps({
        "status": "PASS", "device": str(controller.device), "samples_passed": len(samples["samples"]),
        "maximum_control_error": maximum_error, "horizon": controller.horizon,
        "model_dt_sec": controller.model_dt, "command_period_sec": controller.control_period,
        "checkpoint_sha256": hashlib.sha256(args.model.read_bytes()).hexdigest(),
    }, indent=2))


if __name__ == "__main__":
    main()
