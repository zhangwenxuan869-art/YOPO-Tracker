"""Execute the pinned official NMS method without importing the ROS launch script."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from experiments.baseline_probe import observe_call


@pytest.fixture
def official_nms():
    source = Path(__file__).resolve().parents[2] / "YOPO/test_yopo_ros.py"
    tree = ast.parse(source.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "YopoNet")
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "NMS")
    namespace = {"np": np}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), "exec"), namespace)
    return namespace["NMS"]


@pytest.mark.parametrize("score, expected", [
    ([0.1, 0.2, 0.3], (1, 0)),
    ([0.91, 0.2, 0.3], (0, 1)),
    ([0.91, 0.92, 0.93], (1, 1)),
    ([0.9, 0.9, 0.9], (1, 0)),
])
def test_observer_preserves_official_selection(official_nms, score, expected):
    node = SimpleNamespace(conf_thresh=0.9, ekf_thresh=-1)
    original = lambda *args: official_nms(node, *args)
    receipts = []
    result = observe_call(original, lambda a, k, r: receipts.append(r))(
        np.array([3.0, 1.0, 2.0]), np.array(score), np.zeros((3, 3)))
    assert result == expected
    assert receipts == [expected]


def test_ekf_rejection_is_not_replayed_by_observer(official_nms):
    calls = []

    def update(targets):
        calls.append(targets.copy())
        return np.array([], dtype=int), None, False

    node = SimpleNamespace(conf_thresh=0.9, ekf_thresh=2.0,
                           EKF=SimpleNamespace(predict_and_update=update))
    result = observe_call(lambda *args: official_nms(node, *args), lambda *args: None)(
        np.array([0.0, 2.0, 3.0]), np.array([0.99, 0.1, 0.2]), np.zeros((3, 3)))
    assert result == (1, 0)  # rejected anchor 0 must not be the fallback
    assert len(calls) == 1
