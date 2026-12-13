"""D0: inspect a pinned baseline, smoke-test its policy, or observe its ROS entrypoint.

No replacement decoder, selector, estimator, controller, or synthetic E0 data lives here.
Run from the research checkout: python -m experiments.baseline_probe --help.
"""
from __future__ import annotations

import argparse
import functools
import hashlib
import importlib
import json
import os
from pathlib import Path
import platform
import runpy
import shutil
import subprocess
import sys
import time
from datetime import datetime, timezone

BASE_SHA = "d313f8610195dc986caceff7a3616f63d7e6f31f"
WEIGHT = "YOPO/saved/YOPO_1/epoch50.pth"
WEIGHT_BLOB = "f6f4da7cea3958c77f35e10e86fe2cdcc494a42e"
SIM_SHA256 = "b39ffdaabdc0f9c94bc245b73254bf34229882cbffccca7c3febbab83db8eec1"
OUTPUT_NAMES = ("endstate", "target", "cost", "score", "time")


class RecordingComplete(Exception):
    """Leave the official executor between completed frames; shut ROS down outside callbacks."""


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def command(argv, cwd=None, timeout=30):
    """Capture a bounded command without a shell or environment/credential dump."""
    try:
        result = subprocess.run(argv, cwd=cwd, capture_output=True, text=True, timeout=timeout)
        return {"command": argv, "exit_code": result.returncode,
                "stdout": result.stdout, "stderr": result.stderr}
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"command": argv, "exit_code": None, "error": str(exc)}


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n")


def verify_baseline(repo):
    repo = Path(repo).resolve(strict=True)
    head = command(["git", "rev-parse", "HEAD"], repo)
    if head.get("stdout", "").strip() != BASE_SHA:
        raise ValueError(f"baseline HEAD must be {BASE_SHA}")
    dirty = command(["git", "status", "--porcelain", "--untracked-files=no"], repo)
    if dirty["exit_code"] != 0 or dirty["stdout"]:
        raise ValueError("baseline tracked files must be unchanged")
    blob = command(["git", "hash-object", WEIGHT], repo)
    if blob.get("stdout", "").strip() != WEIGHT_BLOB:
        raise ValueError("official weight Git blob does not match")
    return {"base_sha": BASE_SHA, "weight_blob": WEIGHT_BLOB,
            "weight_sha256": sha256(repo / WEIGHT), "weight_bytes": (repo / WEIGHT).stat().st_size}


def source_inventory(root):
    """Fingerprint historical source without copying its contents or following data links."""
    excluded = {".git", "build", "install", "log", "logs", "runs", "outputs", "weights",
                "models", "datasets", "dataset", "cache", ".cache", "__pycache__", "node_modules",
                ".local-runtime", ".runtime", "artifacts", "audit_outputs", ".pytest_cache"}
    files = []
    for directory, children, names in os.walk(root, followlinks=False):
        children[:] = sorted(n for n in children if n not in excluded and not n.startswith(".research"))
        for name in sorted(names):
            path = Path(directory) / name
            if path.is_symlink() or path.suffix not in {".py", ".sh", ".yaml", ".yml", ".json", ".md"}:
                continue
            files.append({"path": str(path.relative_to(root)), "sha256": sha256(path),
                          "bytes": path.stat().st_size})
    digest = hashlib.sha256(json.dumps(files, sort_keys=True).encode()).hexdigest()
    return {"files": files, "manifest_sha256": digest}


def inspect(args):
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    report = {"created_utc": utc_now(), "platform": platform.platform(),
              "python": sys.version, "executable": sys.executable,
              "ros_distro": os.environ.get("ROS_DISTRO"), "status": "PREFLIGHT_ONLY",
              "disk_free_bytes": shutil.disk_usage(out).free,
              "baseline": verify_baseline(args.repo),
              "os_release": Path("/etc/os-release").read_text(), "checks": {}, "imports": {}}
    for name, argv in {
        "gpu": ["nvidia-smi"], "memory": ["free", "-b"],
        "ros_doctor": ["ros2", "doctor", "--report"],
        "pip_check": [sys.executable, "-m", "pip", "check"],
        "pip_freeze": [sys.executable, "-m", "pip", "freeze"],
    }.items():
        report["checks"][name] = command(argv)
    for name in ("torch", "numpy", "scipy", "cv2", "ruamel.yaml", "rclpy", "message_filters", "quadrotor_msgs.msg"):
        try:
            module = importlib.import_module(name)
            item = {"available": True, "version": getattr(module, "__version__", None),
                    "path": getattr(module, "__file__", None)}
            if name == "torch":
                item["cuda_available"] = module.cuda.is_available()
                item["cuda_version"] = module.version.cuda
                if item["cuda_available"]:
                    item["gpu"] = module.cuda.get_device_name(0)
            report["imports"][name] = item
        except Exception as exc:
            report["imports"][name] = {"available": False, "error": str(exc)}
    if args.simulator_zip:
        path = Path(args.simulator_zip)
        report["simulator"] = {"bytes": path.stat().st_size, "sha256": sha256(path)}
        report["simulator"]["verified"] = (report["simulator"]["sha256"] == SIM_SHA256
                                              and report["simulator"]["bytes"] == 318122642)
    report["history"] = []
    for location in args.history:
        path = Path(location).resolve()
        entry = {"path": str(path), "exists": path.exists(), "runtime_verified": False}
        if path.exists():
            entry["children"] = sorted(p.name for p in path.iterdir())
            entry["source_inventory"] = source_inventory(path)
            candidates = [path] + [p for p in path.iterdir() if p.is_dir() and (p / ".git").exists()]
            entry["repositories"] = []
            for candidate in candidates:
                if not (candidate / ".git").exists():
                    continue
                entry["repositories"].append({"path": str(candidate), **{
                    key: command(["git", "--no-optional-locks", *argv], candidate)
                    for key, argv in {"head": ["rev-parse", "HEAD"], "status": ["status", "--short", "--branch"],
                                      "branches": ["branch", "-a"], "diff_stat": ["diff", "--stat"]}.items()}})
        report["history"].append(entry)
    write_json(out / "preflight.json", report)
    print(json.dumps({"report": str(out / "preflight.json"), "status": report["status"]}))
    return 0


def load_policy(repo, device):
    import torch
    verify_baseline(repo)
    sys.path.insert(0, str(Path(repo).resolve() / "YOPO"))
    from config.config import cfg
    cfg["train"] = False
    from policy.yopo_network import YopoNetwork
    if device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA requested but unavailable; no silent CPU fallback")
    policy = YopoNetwork().to(device).eval()
    policy.load_state_dict(torch.load(Path(repo) / WEIGHT, map_location=device, weights_only=True))
    return policy, cfg


def smoke(args):
    import numpy as np
    import torch
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    policy, cfg = load_policy(args.repo, args.device)
    from policy.state_transform import StateTransform
    torch.manual_seed(0)
    image = torch.zeros((1, 4, cfg["image_height"], cfg["image_width"]), device=args.device)
    obs = StateTransform().prepare_input(torch.zeros((1, 6), device=args.device))
    elapsed = []
    with torch.inference_mode():
        policy(image, obs)
        for _ in range(args.iterations):
            if args.device == "cuda":
                torch.cuda.synchronize()
            start = time.perf_counter_ns()
            outputs = policy(image, obs)
            if args.device == "cuda":
                torch.cuda.synchronize()
            elapsed.append((time.perf_counter_ns() - start) / 1e6)
    expected = [(1, 9, cfg["vertical_num"], cfg["horizon_num"]),
                (1, 3, cfg["vertical_num"], cfg["horizon_num"])] + [
                    (1, cfg["vertical_num"], cfg["horizon_num"])] * 3
    assert len(outputs) == 5
    arrays = {}
    for name, value, shape in zip(OUTPUT_NAMES, outputs, expected):
        assert tuple(value.shape) == shape, (name, value.shape, shape)
        assert torch.isfinite(value).all(), name
        arrays[name] = value.detach().cpu().numpy()
    np.savez_compressed(out / "outputs.npz", **arrays)
    report = {"status": "SMOKE_ONLY", "closed_loop_verified": False,
              "input": "all-zero synthetic RGB-D/state; not an E0 recording",
              "device": args.device, "torch": torch.__version__, "iterations": args.iterations,
              "shapes": {k: list(v.shape) for k, v in arrays.items()}, "forward_ms": elapsed,
              "p50_ms": float(np.percentile(elapsed, 50)), "p95_ms": float(np.percentile(elapsed, 95)),
              "baseline": verify_baseline(args.repo)}
    write_json(out / "smoke.json", report)
    print(json.dumps(report))
    return 0


class EventWriter:
    """Append-only session writer. Failure propagates so a broken recording cannot pass."""
    def __init__(self, out):
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=False)
        self.stream = (self.out / "events.jsonl").open("x", buffering=1)
        self.sequence = 0
        self.epoch = 0
        self.frame = None

    def emit(self, kind, **payload):
        item = {"seq": self.sequence, "epoch": self.epoch, "frame": self.frame,
                "kind": kind, "wall_ns": time.time_ns(), "monotonic_ns": time.perf_counter_ns(), **payload}
        self.stream.write(json.dumps(item, ensure_ascii=False, allow_nan=False) + "\n")
        self.sequence += 1
        return item

    def close(self):
        self.stream.close()


def observe_call(original, observe, before=None):
    """Forward exactly once. Never repeat a stateful method to obtain a diagnostic."""
    @functools.wraps(original)
    def wrapped(*args, **kwargs):
        if before is not None:
            before(args, kwargs)
        result = original(*args, **kwargs)
        observe(args, kwargs, result)
        return result
    return wrapped


def attach_probe(node, writer):
    """Called after official __init__; subscriptions already use class hooks installed below."""
    import numpy as np
    from rclpy.serialization import serialize_message
    from rosidl_runtime_py.convert import message_to_ordereddict

    def array(value):
        if hasattr(value, "detach"):
            return value.detach().cpu().numpy().copy()
        return np.asarray(value).copy()

    state = {"arrays": None, "count": 0}

    def collect(prefix, values):
        if state["arrays"] is not None:
            for key, value in values.items():
                state["arrays"][f"{prefix}_{key}"] = array(value)

    def forward(module, inputs, result):
        collect("input", {"rgbd": inputs[0], "obs": inputs[1]})
        collect("output", dict(zip(OUTPUT_NAMES, result)))

    handle = node.policy.register_forward_hook(forward)
    node._d0_hook_handle = handle

    def nms(args, kwargs, result):
        collect("nms", dict(zip(("cost", "score", "target_world"), args)))
        writer.emit("nms", action_id=int(result[0]), have_target=int(result[1]))

    def nms_state(phase):
        collect(phase, {name: getattr(node.EKF, name) for name in
                       ("x", "Sigma", "anchor", "hits", "blind_time", "lost_time", "lost")
                       if getattr(node.EKF, name, None) is not None
                       and name != "lost_time"})  # initial lost_time=inf is a valid sentinel

    original_nms_observer = nms
    def after_nms(args, kwargs, result):
        nms_state("ekf_after")
        original_nms_observer(args, kwargs, result)

    node.NMS = observe_call(node.NMS, after_nms, before=lambda a, k: nms_state("ekf_before"))
    node.process_output = observe_call(node.process_output,
        lambda args, kwargs, result: collect("decoded", dict(zip(
            ("endstate", "target", "cost", "have_target", "duration", "action_id"), result))))

    class PublisherProxy:
        def __init__(self, publisher):
            self.publisher = publisher

        def __getattr__(self, name):
            return getattr(self.publisher, name)

        def publish(self, msg):
            payload = message_to_ordereddict(msg)
            result = self.publisher.publish(msg)
            writer.emit("command", message=payload)
            return result

    node.ctrl_pub = PublisherProxy(node.ctrl_pub)
    node._d0_probe = (writer, state, serialize_message)


def instrument_class(cls, writer, max_frames=300, compressed=False):
    import numpy as np
    original_init = cls.__init__
    original_images = cls.callback_images
    original_respawn = cls.callback_respawn

    def init(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        attach_probe(self, writer)
        writer.emit("ready")

    def images(self, depth, rgb):
        _, state, serialize = self._d0_probe
        frame = state["count"]
        state["count"] += 1
        writer.frame = frame
        state["arrays"] = {"ros_depth": np.frombuffer(serialize(depth), dtype=np.uint8).copy(),
                           "ros_rgb": np.frombuffer(serialize(rgb), dtype=np.uint8).copy(),
                           "ros_odom": np.frombuffer(serialize(self.odom), dtype=np.uint8).copy()}
        for name in ("desire_pos", "desire_vel", "desire_acc", "target", "last_yaw"):
            value = getattr(self, name, None)
            if value is not None:
                state["arrays"][f"state_before_{name}"] = np.asarray(value).copy()
        writer.emit("frame_start", odom_initialized=bool(self.odom_init),
                    depth_stamp={"sec": depth.header.stamp.sec, "nanosec": depth.header.stamp.nanosec},
                    rgb_stamp={"sec": rgb.header.stamp.sec, "nanosec": rgb.header.stamp.nanosec},
                    clock_ns=self.get_clock().now().nanoseconds,
                    control_time=self.ctrl_time, target_seen=bool(self.target_seen))
        try:
            result = original_images(self, depth, rgb)
            filename = f"frame_{frame:06d}.npz"
            save = np.savez_compressed if compressed else np.savez
            save(writer.out / filename, **state["arrays"])
            writer.emit("frame_complete", file=filename, sha256=sha256(writer.out / filename),
                        bytes=(writer.out / filename).stat().st_size,
                        has_policy="output_endstate" in state["arrays"],
                        target_seen=bool(self.target_seen), searching=bool(self.searching),
                        hovering=bool(self.hovering))
            if state["count"] >= max_frames:
                writer.emit("record_limit", max_frames=max_frames)
                raise RecordingComplete()
            return result
        except RecordingComplete:
            raise
        except BaseException as exc:
            writer.emit("frame_error", error=repr(exc))
            raise
        finally:
            state["arrays"] = None
            writer.frame = None

    def respawn(self, msg):
        result = original_respawn(self, msg)
        if msg.data:
            writer.epoch += 1
            writer.emit("reset", odom_initialized=bool(self.odom_init),
                        control_time=self.ctrl_time, target_seen=bool(self.target_seen))
        return result

    cls.__init__, cls.callback_images, cls.callback_respawn = init, images, respawn
    def restore():
        cls.__init__, cls.callback_images, cls.callback_respawn = original_init, original_images, original_respawn
    return restore


def record(args):
    """Execute the untouched official settings/main through runpy, hooking before node creation."""
    import rclpy
    verify_baseline(args.repo)
    repo = Path(args.repo).resolve()
    sys.path.insert(0, str(repo / "YOPO"))
    writer = EventWriter(args.out)
    writer.emit("session_start", baseline=verify_baseline(repo), schema=1,
                max_frames=args.max_frames, compressed=args.compressed,
                note="tensor copies synchronize CUDA; measure recorder perturbation separately")
    saved_profile = sys.getprofile()
    saved_argv = sys.argv[:]
    hooked = False
    restore = None
    # runpy creates the actual class in __main__; intercept its definition before __init__ runs.
    def profiler(frame, event, arg):
        nonlocal hooked, restore
        if not hooked and event == "call" and frame.f_code.co_name == "parser":
            cls = frame.f_globals.get("YopoNet")
            if cls is not None:
                restore = instrument_class(cls, writer, args.max_frames, args.compressed)
                hooked = True
                sys.setprofile(saved_profile)
    try:
        sys.argv = [str(repo / "YOPO/test_yopo_ros.py"), "--trial=1", "--epoch=50"]
        sys.setprofile(profiler)
        runpy.run_path(sys.argv[0], run_name="__main__")
        if not hooked:
            raise RuntimeError("official entrypoint hook was not installed")
        writer.emit("session_end", clean=True)
    except RecordingComplete:
        writer.emit("session_end", clean=True, reason="frame_limit")
    except BaseException as exc:
        writer.emit("session_error", error=repr(exc))
        raise
    finally:
        sys.setprofile(saved_profile)
        sys.argv = saved_argv
        if restore is not None:
            restore()
        if rclpy.ok():
            rclpy.try_shutdown()
        writer.close()
    return 0


def validate_recording(path, min_frames=100, require_reset=True, require_commands=True):
    import numpy as np
    root = Path(path).resolve()
    events = [json.loads(line) for line in (root / "events.jsonl").read_text().splitlines()]
    errors, frames, nms, complete_keys, completed = [], set(), set(), set(), 0
    expected_epoch = 0
    for seq, event in enumerate(events):
        if event["seq"] != seq:
            errors.append("non-contiguous event sequence")
        if event["kind"] == "reset":
            expected_epoch += 1
        if event["epoch"] != expected_epoch:
            errors.append("invalid reset epoch")
        if event["kind"] in ("session_error", "frame_error"):
            errors.append(event["kind"])
        key = (event["epoch"], event["frame"])
        if event["kind"] == "frame_start":
            if key in frames:
                errors.append("duplicate frame")
            frames.add(key)
        if event["kind"] == "nms":
            if key in nms:
                errors.append("NMS called more than once per frame")
            nms.add(key)
        if event["kind"] != "frame_complete":
            continue
        if key in complete_keys:
            errors.append("duplicate frame completion")
            continue
        complete_keys.add(key)
        file = (root / event["file"]).resolve()
        if file.parent != root or file.suffix != ".npz":
            errors.append("unsafe frame path")
            continue
        if not file.is_file() or sha256(file) != event["sha256"] or file.stat().st_size != event["bytes"]:
            errors.append(f"corrupt or missing frame: {event['file']}")
            continue
        if key not in frames:
            errors.append("frame completed without start")
        if not event["has_policy"]:
            continue
        if key not in nms:
            errors.append("policy frame has no NMS receipt")
        with np.load(file, allow_pickle=False) as arrays:
            required = {"ros_rgb", "ros_depth", "ros_odom", "input_rgbd", "input_obs"}
            required.update(f"output_{name}" for name in OUTPUT_NAMES)
            required.update(f"nms_{name}" for name in ("cost", "score", "target_world"))
            required.update(f"decoded_{name}" for name in ("endstate", "target", "cost", "have_target", "duration", "action_id"))
            missing = required - set(arrays.files)
            if missing:
                errors.append(f"missing arrays: {sorted(missing)}")
            for name in arrays.files:
                if not np.isfinite(arrays[name]).all():
                    errors.append(f"nonfinite array: {name}")
            shapes = {"input_rgbd": (1, 4, 192, 320), "input_obs": (1, 6, 3, 5),
                      "output_endstate": (1, 9, 3, 5), "output_target": (1, 3, 3, 5),
                      "nms_cost": (15,), "nms_score": (15,), "nms_target_world": (3, 15)}
            shapes.update({f"output_{k}": (1, 3, 5) for k in ("cost", "score", "time")})
            for name, shape in shapes.items():
                if name in arrays and arrays[name].shape != shape:
                    errors.append(f"invalid array shape: {name}")
        completed += 1
    if completed < min_frames:
        errors.append(f"only {completed} policy frames; need {min_frames}")
    if frames != complete_keys:
        errors.append("unfinished frame")
    if require_reset and expected_epoch == 0:
        errors.append("no reset observed")
    if require_commands and not any(e["kind"] == "command" for e in events):
        errors.append("no published command observed")
    if not events or events[0]["kind"] != "session_start" or events[-1]["kind"] != "session_end":
        errors.append("session did not close cleanly")
    return {"status": "RECORDING_VALID" if not errors else "BLOCKED_TEST", "policy_frames": completed,
            "resets": expected_epoch, "commands": sum(e["kind"] == "command" for e in events),
            "errors": errors, "closed_loop_acceptance": "requires scenario evidence and recorder A/B"}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    for name in ("inspect", "smoke", "record"):
        sub = commands.add_parser(name)
        sub.add_argument("--repo", required=True, help="untouched pinned official checkout")
        sub.add_argument("--out", required=True, help="new directory; existing data is never overwritten")
        if name == "inspect":
            sub.add_argument("--history", action="append", default=[])
            sub.add_argument("--simulator-zip")
        if name == "smoke":
            sub.add_argument("--device", choices=("cpu", "cuda"), default="cuda")
            sub.add_argument("--iterations", type=int, default=20)
        if name == "record":
            sub.add_argument("--max-frames", type=int, default=300,
                             help="stop after this many callbacks to bound external storage")
            sub.add_argument("--compressed", action="store_true",
                             help="compress frames; substantially increases observer CPU overhead")
    sub = commands.add_parser("validate")
    sub.add_argument("--recording", required=True)
    args = parser.parse_args(argv)
    try:
        if args.mode == "validate":
            result = validate_recording(args.recording)
            print(json.dumps(result, indent=2))
            return int(bool(result["errors"]))
        if args.mode == "smoke" and args.iterations < 1:
            parser.error("--iterations must be positive")
        if args.mode == "record" and args.max_frames < 1:
            parser.error("--max-frames must be positive")
        return {"inspect": inspect, "smoke": smoke, "record": record}[args.mode](args)
    except Exception as exc:
        print(json.dumps({"status": "BLOCKED_TEST", "error": str(exc)}), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
