from pathlib import Path

import pytest

from experiments.baseline_ab import official_settings


def test_ab_uses_exact_official_settings():
    settings = official_settings(Path(__file__).resolve().parents[2])
    assert settings["use_tensorrt"] == 0
    assert settings["simulation"] is True
    assert settings["plan_from_reference"] is False
    assert settings["conf_thresh"] == 0.9
    assert settings["odom_topic"] == "/drone_0/odom"


def test_unknown_settings_expression_is_rejected(tmp_path):
    (tmp_path / "YOPO").mkdir()
    (tmp_path / "YOPO/test_yopo_ros.py").write_text("settings = {'example': args.unexpected}\n")
    with pytest.raises(ValueError):
        official_settings(tmp_path)
