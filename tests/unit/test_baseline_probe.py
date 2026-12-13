import json
from pathlib import Path

import numpy as np
import pytest

from experiments.baseline_probe import (EventWriter, OUTPUT_NAMES, RecordingComplete,
                                       instrument_class, observe_call, sha256, validate_recording)


def test_stateful_method_runs_once_and_preserves_result_identity():
    calls, observations = [], []
    result = object()

    def original(value):
        calls.append(value)
        return result

    wrapped = observe_call(original, lambda a, k, r: observations.append((a, k, r)))
    assert wrapped(42) is result
    assert calls == [42]
    assert observations == [((42,), {}, result)]


def test_original_exception_is_not_swallowed_or_retried():
    calls, observations = [], []
    failure = RuntimeError("original failure")

    def original():
        calls.append(1)
        raise failure

    with pytest.raises(RuntimeError) as caught:
        observe_call(original, lambda *a: observations.append(1))()
    assert caught.value is failure
    assert calls == [1]
    assert observations == []


def make_recording(path):
    writer = EventWriter(path)
    writer.emit("session_start")
    writer.frame = 0
    writer.emit("frame_start")
    writer.emit("nms", action_id=1, have_target=0)
    arrays = {k: np.ones(1) for k in (
        "ros_rgb", "ros_depth", "ros_odom", "input_rgbd", "input_obs",
        "nms_cost", "nms_score", "nms_target_world",
        "decoded_endstate", "decoded_target", "decoded_cost", "decoded_have_target",
        "decoded_duration", "decoded_action_id")}
    arrays.update({f"output_{k}": np.ones(1) for k in OUTPUT_NAMES})
    shapes = {"input_rgbd": (1, 4, 192, 320), "input_obs": (1, 6, 3, 5),
              "output_endstate": (1, 9, 3, 5), "output_target": (1, 3, 3, 5),
              "nms_cost": (15,), "nms_score": (15,), "nms_target_world": (3, 15)}
    shapes.update({f"output_{k}": (1, 3, 5) for k in ("cost", "score", "time")})
    arrays.update({k: np.ones(v, dtype=np.float32) for k, v in shapes.items()})
    frame = path / "frame_000000.npz"
    np.savez_compressed(frame, **arrays)
    writer.emit("frame_complete", file=frame.name, sha256=sha256(frame),
                bytes=frame.stat().st_size, has_policy=True)
    writer.frame = None
    writer.emit("command", message={"trajectory_flag": 1})
    writer.epoch += 1
    writer.emit("reset")
    writer.emit("session_end", clean=True)
    writer.close()
    return frame


def test_recording_validates_but_never_claims_closed_loop_acceptance(tmp_path):
    make_recording(tmp_path / "run")
    result = validate_recording(tmp_path / "run", min_frames=1)
    assert result["status"] == "RECORDING_VALID"
    assert result["policy_frames"] == 1
    assert "requires" in result["closed_loop_acceptance"]
    assert validate_recording(tmp_path / "run")["status"] == "BLOCKED_TEST"


def test_corrupt_frame_is_rejected(tmp_path):
    frame = make_recording(tmp_path / "run")
    frame.write_bytes(b"truncated")
    result = validate_recording(tmp_path / "run", min_frames=1)
    assert any("corrupt" in e for e in result["errors"])


@pytest.mark.parametrize("mutation, expected", [
    ("duplicate_nms", "more than once"),
    ("epoch", "invalid reset epoch"),
    ("incomplete", "close cleanly"),
    ("traversal", "unsafe frame path"),
    ("missing_command", "no published command"),
])
def test_invalid_evidence_cannot_pass(tmp_path, mutation, expected):
    run = tmp_path / "run"
    make_recording(run)
    log = run / "events.jsonl"
    events = [json.loads(line) for line in log.read_text().splitlines()]
    if mutation == "duplicate_nms":
        events.insert(3, dict(events[2]))
    elif mutation == "epoch":
        events[1]["epoch"] = 6
    elif mutation == "incomplete":
        events.pop()
    elif mutation == "traversal":
        next(e for e in events if e["kind"] == "frame_complete")["file"] = "../outside.npz"
    else:
        events = [e for e in events if e["kind"] != "command"]
    for seq, event in enumerate(events):
        event["seq"] = seq
    log.write_text("".join(json.dumps(e) + "\n" for e in events))
    assert any(expected in e for e in validate_recording(run, min_frames=1)["errors"])


def test_existing_evidence_is_never_overwritten(tmp_path):
    with pytest.raises(FileExistsError):
        EventWriter(tmp_path)


def test_frame_limit_leaves_callback_without_shutdown_or_false_frame_error(tmp_path):
    from types import SimpleNamespace as NS

    class Official:
        def __init__(self):
            pass

        def callback_images(self, depth, rgb):
            return "original_result"

        def callback_respawn(self, msg):
            pass

    writer = EventWriter(tmp_path / "recording")
    writer.emit("session_start")
    state = {"count": 0, "arrays": None}
    node = NS(_d0_probe=(writer, state, lambda m: b"original_ros_bytes"),
              odom=object(), odom_init=True, ctrl_time=None, target_seen=False,
              searching=False, hovering=False, get_clock=lambda: NS(now=lambda: NS(nanoseconds=123)))
    message = NS(header=NS(stamp=NS(sec=1, nanosec=0)))
    restore = instrument_class(Official, writer, max_frames=1)
    try:
        with pytest.raises(RecordingComplete):
            Official.callback_images(node, message, message)
        assert state["count"] == 1
        assert writer.frame is None
    finally:
        restore()
        writer.close()
    events = [json.loads(line) for line in (writer.out / "events.jsonl").read_text().splitlines()]
    assert [e["kind"] for e in events] == ["session_start", "frame_start", "frame_complete", "record_limit"]
