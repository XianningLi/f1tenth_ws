"""Compare actual checkpoint inference with the supplied deployment fixtures."""

import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from dpc.dynamics import make_tracking_features, rollout_sequence
from dpc.neural_controller import FEATURE_LAYOUT, NeuralController


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def controller():
    return NeuralController(ROOT / "models" / "dpc.pt")


def test_original_checkpoint_matches_model_card_hash(controller):
    card = json.loads((ROOT / "models" / "model_card.json").read_text(encoding="utf-8"))
    assert hashlib.sha256((ROOT / "models" / "dpc.pt").read_bytes()).hexdigest() == card["checkpoint_sha256"]
    assert controller.method == "dpc" and controller.horizon == 8
    assert controller.model_dt == 0.2 and controller.control_period == 0.1


def test_all_supplied_known_input_outputs(controller):
    fixtures = json.loads((ROOT / "test" / "inference_samples.json").read_text(encoding="utf-8"))
    for sample in fixtures["samples"]:
        state = np.asarray(sample["state"], dtype=float)
        reference = np.array([state[0], sample["y_ref"], sample["v_ref"], 0.0])
        features = make_tracking_features(state, reference)
        sequence = controller.predict_sequence(features)
        assert sequence.shape == (2, 8)
        np.testing.assert_allclose(sequence[:, 0], sample["expected_control"],
                                   rtol=fixtures["relative_tolerance"], atol=fixtures["absolute_tolerance"])
        np.testing.assert_allclose(controller.act(features), sequence[:, 0])


def test_one_network_call_produces_entire_rollout(controller):
    calls = []
    hook = controller.model.register_forward_hook(lambda *args: calls.append(1))
    try:
        state = np.array([0, 0.4, 2, 0])
        sequence = controller.predict_sequence(make_tracking_features(state, [0, 1.2, 4, 0]))
        states, applied = rollout_sequence(state, sequence, controller.model_dt, controller.vehicle)
    finally:
        hook.remove()
    assert len(calls) == 1
    assert states.shape == (4, 9)
    np.testing.assert_allclose(applied, sequence)
    assert np.isfinite(states).all()


@pytest.mark.parametrize("features", [
    [0, 0, -0.1, 0, 0, 1], [0, 0, 7, 0, 0, 1], [0, 0, 1, 0, 0, 7],
    [0, 0, float("nan"), 0, 0, 1], [0, 0, 1],
])
def test_bad_network_inputs_are_rejected(controller, features):
    with pytest.raises(ValueError):
        controller.predict_sequence(features)


def test_wrong_checkpoint_method_and_features_are_rejected(tmp_path):
    file = tmp_path / "wrong.pt"
    torch.save({"method": "hfrpc"}, file)
    with pytest.raises(ValueError, match="DPC sequence"):
        NeuralController(file)
    torch.save({"method": "dpc", "feature_layout": list(reversed(FEATURE_LAYOUT))}, file)
    with pytest.raises(ValueError, match="feature layout"):
        NeuralController(file)


def test_missing_model_is_reported(tmp_path):
    with pytest.raises(FileNotFoundError):
        NeuralController(tmp_path / "missing.pt")
