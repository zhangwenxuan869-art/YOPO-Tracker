"""D0 recorder A/B on the same raw ROS messages and fixed event clocks.

Runs the original ROS callbacks in two independent nodes without spinning their
executors. It is a recorder perturbation experiment, not a no-ROS D1 adapter or
a bridge/closed-loop throughput benchmark. Use a separate ROS_DOMAIN_ID.
"""
import argparse
import ast
import json
from pathlib import Path
import runpy
import sys
import time
from types import SimpleNamespace

from experiments.baseline_probe import (EventWriter, OUTPUT_NAMES, instrument_class,
                                       observe_call, sha256, verify_baseline, write_json)


def official_settings(repo):
    tree = ast.parse((Path(repo) / "YOPO/test_yopo_ros.py").read_text())
    expression = next(node.value for node in ast.walk(tree) if isinstance(node, ast.Assign)
                      and any(isinstance(t, ast.Name) and t.id == "settings" for t in node.targets))

    class Arguments(ast.NodeTransformer):
        def visit_Attribute(self, node):
            if isinstance(node.value, ast.Name) and node.value.id == "args" and node.attr == "use_tensorrt":
                return ast.Constant(value=0)
            raise ValueError("unrecognized expression in official settings")

    return ast.literal_eval(Arguments().visit(expression))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", required=True)
    parser.add_argument("--recording", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--max-frames", type=int, default=300)
    args = parser.parse_args(argv)
    if args.max_frames < 100:
        parser.error("at least 100 frame callbacks are required")
    import numpy as np
    import torch
    import rclpy
    from rclpy.serialization import deserialize_message, serialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool
    from builtin_interfaces.msg import Time

    baseline = verify_baseline(args.repo)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    recording = Path(args.recording).resolve()
    events = [json.loads(s) for s in (recording / "events.jsonl").read_text().splitlines()]
    complete = {e["frame"]: e for e in events if e["kind"] == "frame_complete"}
    sys.path.insert(0, str(Path(args.repo).resolve() / "YOPO"))
    module = runpy.run_path(str(Path(args.repo).resolve() / "YOPO/test_yopo_ros.py"),
                            run_name="d0_official_ab")
    cls = module["YopoNet"]
    now = {"wall_ns": 0, "clock_ns": 0}
    # Only the original module's clock reference changes; process/global clocks are untouched.
    cls.callback_images.__globals__["time"] = SimpleNamespace(time=lambda: now["wall_ns"] / 1e9)

    class FixedClock:
        def now(self):
            value = now["clock_ns"]
            return SimpleNamespace(nanoseconds=value,
                                   to_msg=lambda: Time(sec=value // 10**9, nanosec=value % 10**9))

    writer = EventWriter(out / "observed")
    writer.emit("session_start", schema=1, baseline=baseline,
                note="D0 fixed-clock original ROS callback A/B; not a live E0 episode")
    rclpy.init()
    nodes, restore, records = [], None, []
    refs = {"plain": None, "observed": None}
    selections = {"plain": None, "observed": None}
    commands = {"plain": [], "observed": []}
    timings = {"plain": [], "observed": []}
    errors = []
    frames = 0

    class CapturePublisher:
        def __init__(self, publisher, key):
            self.publisher, self.key = publisher, key

        def __getattr__(self, name):
            return getattr(self.publisher, name)

        def publish(self, msg):
            result = self.publisher.publish(msg)
            commands[self.key].append(sha256_bytes(serialize_message(msg)))
            return result

    def sha256_bytes(data):
        import hashlib
        return hashlib.sha256(data).hexdigest()

    def setup(node, key):
        node.get_clock = lambda: FixedClock()
        def capture(module, inputs, outputs):
            refs[key] = outputs  # same small reference-only hook in both A and B
        node.policy.register_forward_hook(capture)
        node.NMS = observe_call(node.NMS, lambda a, k, r: selections.__setitem__(key, tuple(map(int, r))))
        node.ctrl_pub = CapturePublisher(node.ctrl_pub, key)

    try:
        plain = cls(official_settings(args.repo), str(Path(args.repo) / "YOPO/saved/YOPO_1/epoch50.pth"))
        nodes.append(plain)
        # Preserve original bound callbacks before instrumenting the class for the second node.
        callbacks = {"plain": (plain.callback_images, plain.callback_respawn)}
        restore = instrument_class(cls, writer, max_frames=10**9)
        observed = cls(official_settings(args.repo), str(Path(args.repo) / "YOPO/saved/YOPO_1/epoch50.pth"))
        nodes.append(observed)
        callbacks["observed"] = (observed.callback_images, observed.callback_respawn)
        setup(plain, "plain")
        setup(observed, "observed")
        by_key = {"plain": plain, "observed": observed}
        for event in events:
            now.update(wall_ns=event["wall_ns"], clock_ns=event.get("clock_ns", event["wall_ns"]))
            if event["kind"] == "reset":
                for key in by_key:
                    callbacks[key][1](Bool(data=True))
            elif event["kind"] == "command":
                for node in by_key.values():
                    node.control_pub()
            elif event["kind"] == "frame_start":
                if frames >= args.max_frames:
                    break
                receipt = complete.get(event["frame"])
                if receipt is None:
                    raise ValueError("source has unfinished frame")
                frame_path = (recording / receipt["file"]).resolve()
                if frame_path.parent != recording or sha256(frame_path) != receipt["sha256"]:
                    raise ValueError("source recording frame integrity failed")
                with np.load(frame_path, allow_pickle=False) as arrays:
                    depth = deserialize_message(arrays["ros_depth"].tobytes(), Image)
                    rgb = deserialize_message(arrays["ros_rgb"].tobytes(), Image)
                    odom = deserialize_message(arrays["ros_odom"].tobytes(), Odometry)
                for key in by_key:
                    refs[key], selections[key] = None, None
                    if event["odom_initialized"]:
                        by_key[key].callback_odometry(odom)
                # Alternate ordering per pair to reduce systematic warm-cache/order bias.
                order = ("plain", "observed") if frames % 2 == 0 else ("observed", "plain")
                for key in order:
                    if torch.cuda.is_available():
                        torch.cuda.synchronize()
                    start = time.perf_counter_ns()
                    callbacks[key][0](depth, rgb)
                    timings[key].append((time.perf_counter_ns() - start) / 1e6)
                differences = {}
                if (refs["plain"] is None) != (refs["observed"] is None):
                    errors.append(f"frame {frames}: inconsistent policy execution")
                elif refs["plain"] is not None:
                    for name, a, b in zip(OUTPUT_NAMES, refs["plain"], refs["observed"]):
                        a, b = a.detach().cpu().numpy(), b.detach().cpu().numpy()
                        differences[name] = float(np.max(np.abs(a - b)))
                        if not np.allclose(a, b, atol=1e-5, rtol=1e-4):
                            errors.append(f"frame {frames}: {name} differs")
                if selections["plain"] != selections["observed"]:
                    errors.append(f"frame {frames}: NMS selection differs")
                for name in ("target_seen", "searching", "hovering", "ctrl_time"):
                    if getattr(plain, name) != getattr(observed, name):
                        errors.append(f"frame {frames}: state {name} differs")
                records.append({"frame": frames, "source_frame": event["frame"],
                                "max_abs_output_difference": differences,
                                "selection": selections["plain"],
                                "plain_ms": timings["plain"][-1], "observed_ms": timings["observed"][-1]})
                frames += 1
        if commands["plain"] != commands["observed"]:
            errors.append("published command bytes differ with the same fixed ROS clock")
        if not commands["plain"]:
            errors.append("no control commands exercised; enlarge the source segment")
        if frames < 100:
            errors.append("fewer than 100 callbacks replayed")
        writer.emit("session_end", clean=True)
        result = {"status": "PASS" if not errors else "BLOCKED_TEST", "baseline": baseline,
                  "frames": frames, "commands_compared": len(commands["plain"]),
                  "clock": "source frame/event clocks fixed identically for both original ROS nodes",
                  "input": "same real serialized depth/RGB/odometry; source reset/control event sequence",
                  "scope": "recorder A/B only; not source-episode reproduction, D1 adapter, or live throughput",
                  "plain_p50_ms": float(np.percentile(timings["plain"], 50)),
                  "plain_p95_ms": float(np.percentile(timings["plain"], 95)),
                  "observed_p50_ms": float(np.percentile(timings["observed"], 50)),
                  "observed_p95_ms": float(np.percentile(timings["observed"], 95)),
                  "records": records, "errors": errors}
        write_json(out / "ab_report.json", result)
        print(json.dumps({k: v for k, v in result.items() if k != "records"}, indent=2))
        return int(bool(errors))
    finally:
        if restore:
            restore()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()
        writer.close()


if __name__ == "__main__":
    raise SystemExit(main())
