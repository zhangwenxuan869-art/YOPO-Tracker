import json

import numpy as np
import pytest

from experiments.baseline_probe import OUTPUT_NAMES, sha256
from experiments.baseline_review import create, verify


def source(root):
    root.mkdir()
    events = []
    for i in range(6):
        path = root / f"frame_{i:06d}.npz"
        arrays = {k: np.array([i], dtype=np.float32) for k in
                  ("ros_rgb", "ros_depth", "ros_odom", "input_rgbd", "input_obs")}
        arrays.update({f"output_{k}": np.array([i], dtype=np.float32) for k in OUTPUT_NAMES})
        np.savez(path, **arrays)
        events.append({"kind": "nms", "frame": i, "have_target": i % 2, "seq": len(events)})
        events.append({"kind": "frame_complete", "frame": i, "has_policy": True,
                       "file": path.name, "seq": len(events), "sha256": sha256(path)})
    (root / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
    return root


def test_lossless_review_pack_roundtrip(tmp_path):
    recording = source(tmp_path / "source")
    archive = tmp_path / "review.tar.xz"
    result = create([recording], archive, count=4)
    assert result["status"] == "REVIEW_INTEGRITY_PASS"
    assert result["samples"] == 4
    assert verify(archive) == result
    with pytest.raises(FileExistsError):
        create([recording], archive, count=4)


def test_review_pack_rejects_changed_source(tmp_path):
    recording = source(tmp_path / "source")
    (recording / "frame_000000.npz").write_bytes(b"changed")
    with pytest.raises(ValueError):
        create([recording], tmp_path / "review.tar.xz", count=4)
