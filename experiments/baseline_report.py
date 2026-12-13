"""Recompute D0 metrics and small sensor videos from the full local original sessions."""
import argparse
import csv
import json
from pathlib import Path
import subprocess

from experiments.baseline_probe import validate_recording, write_json


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", required=True)
    parser.add_argument("--stage-dir", required=True)
    args = parser.parse_args(argv)
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    runtime, stage = Path(args.runtime), Path(args.stage_dir)
    for name in ("metrics", "figures", "videos"):
        (stage / name).mkdir(exist_ok=True, parents=True)
    rows, tracking_rows, summaries = [], [], {}
    runs = ("official_take01", "official_respawn", "official_sweep")
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.5), layout="constrained")
    for name, ax in zip(runs, axes):
        root = runtime / name
        validation = validate_recording(root)
        write_json(stage / "metrics" / f"{name}_validation.json", validation)
        if validation["errors"]:
            raise ValueError(f"{name}: {validation['errors']}")
        events = [json.loads(s) for s in (root / "events.jsonl").read_text().splitlines()]
        evaluation = [json.loads(s) for s in (root / "evaluation.jsonl").read_text().splitlines()]
        starts = {e["frame"]: e for e in events if e["kind"] == "frame_start"}
        nms = {e["frame"]: e for e in events if e["kind"] == "nms"}
        complete = [e for e in events if e["kind"] == "frame_complete" and e["has_policy"]]
        truth = [e for e in evaluation if e["kind"] == "target_truth"]
        tt = np.array([e["stamp"][0] + e["stamp"][1] / 1e9 for e in truth])
        xy = np.array([e["position"][:2] for e in truth])
        resets = np.array([e["wall_ns"] / 1e9 for e in events if e["kind"] == "reset"])
        matched = []
        latencies = []
        for e in complete:
            start = starts[e["frame"]]
            rgb = start["rgb_stamp"]["sec"] + start["rgb_stamp"]["nanosec"] / 1e9
            depth = start["depth_stamp"]["sec"] + start["depth_stamp"]["nanosec"] / 1e9
            latency = (e["monotonic_ns"] - start["monotonic_ns"]) / 1e6
            latencies.append(latency)
            hit = nms[e["frame"]]["have_target"]
            rows.append({"recording": name, "frame": e["frame"], "epoch": e["epoch"],
                         "rgb_time_s": rgb, "depth_time_s": depth, "have_target": hit,
                         "searching": e["searching"], "hovering": e["hovering"],
                         "callback_including_observer_ms": latency})
            if not hit or not len(tt) or np.any(np.abs(resets - rgb) < 0.1):
                continue
            i = int(np.argmin(np.abs(tt - rgb)))
            if abs(tt[i] - rgb) > 0.05:
                continue
            with np.load(root / e["file"], allow_pickle=False) as arrays:
                target = arrays["decoded_target"]
                error = float(np.linalg.norm(target[:2] - xy[i]))
            matched.append(error)
            tracking_rows.append({"recording": name, "frame": e["frame"], "rgb_time_s": rgb,
                                  "truth_delta_s": float(tt[i] - rgb), "horizontal_error_m": error})
        loss_runs, active = [], None
        values = list(nms.values())
        for i, e in enumerate(values):
            if not e["have_target"] and active is None:
                active = i
            elif e["have_target"] and active is not None:
                if active > 0:
                    loss_runs.append({"first_frame": values[active]["frame"],
                                      "last_frame": values[i-1]["frame"],
                                      "duration_wall_s": (e["wall_ns"] - values[active]["wall_ns"]) / 1e9})
                active = None
        summaries[name] = {**validation, "accepted_frames": sum(e["have_target"] for e in values),
            "frame_payload_bytes": sum(e["bytes"] for e in complete), "bounded_no_hit_runs": loss_runs,
            "observed_callback_p50_ms": float(np.percentile(latencies, 50)),
            "observed_callback_p95_ms": float(np.percentile(latencies, 95)),
            "horizontal_error_samples": len(matched),
            "horizontal_error_median_m": float(np.median(matched)) if matched else None,
            "horizontal_error_p95_m": float(np.percentile(matched, 95)) if matched else None,
            "truth_matching": "accepted detections only, nearest capture timestamp <=50ms; exclude +/-100ms of reset; XY only",
            "interpretation": "no-hit is not automatically physical occlusion; observer included in callback times"}
        for kind, color in (("target_truth", "tab:blue"), ("drone_truth", "tab:orange")):
            values = np.array([e["position"][:2] for e in evaluation if e["kind"] == kind], dtype=float)
            if len(values):
                jumps = np.where(np.linalg.norm(np.diff(values, axis=0), axis=1) > 1.5)[0] + 1
                values[jumps] = np.nan
                ax.plot(values[:, 0], values[:, 1], label=kind, color=color, linewidth=1)
        ax.set_title(name)
        ax.set_xlabel("World X (m)")
        ax.set_ylabel("World Y (m)")
        ax.set_aspect("equal", adjustable="datalim")
        ax.legend(fontsize=7)
    fig.savefig(stage / "figures" / "actual_xy_paths.png", dpi=150)
    plt.close(fig)
    for filename, data in (("frames.csv", rows), ("tracking_accepted.csv", tracking_rows)):
        with (stage / "metrics" / filename).open("w") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(data[0]))
            writer.writeheader()
            writer.writerows(data)
    write_json(stage / "metrics" / "run_summary.json", summaries)
    ab = json.loads((runtime / "observer_ab_full/ab_report.json").read_text())
    fig, ax = plt.subplots(figsize=(5, 3.5), layout="constrained")
    x = np.arange(2)
    ax.bar(x - .18, [ab["plain_p50_ms"], ab["plain_p95_ms"]], .36, label="Original callback")
    ax.bar(x + .18, [ab["observed_p50_ms"], ab["observed_p95_ms"]], .36, label="With recorder + disk IO")
    ax.set_xticks(x, ["P50", "P95"])
    ax.set_ylabel("Callback wall time (ms)")
    ax.set_title("Fixed-input recorder A/B (300 callbacks)")
    ax.legend(fontsize=8)
    fig.savefig(stage / "figures" / "recorder_ab.png", dpi=150)
    plt.close(fig)
    for name, first, last, step, label in (("official_take01", 0, 899, 3, "representative_sensor"),
                                          ("official_sweep", 180, 245, 1, "tree_occlusion_sensor")):
        make_video(runtime / name, runtime / "video_frames" / label, stage / "videos" / f"{label}.mp4",
                   first, last, step)
    print(json.dumps({k: {p: v[p] for p in ("policy_frames", "commands", "resets", "horizontal_error_p95_m")}
                      for k, v in summaries.items()}, indent=2))
    return 0


def make_video(root, temp, output, first, last, step):
    import numpy as np
    import cv2
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    temp.mkdir(exist_ok=False, parents=True)
    starts = {e["frame"]: e for e in map(json.loads, (root / "events.jsonl").read_text().splitlines())
              if e["kind"] == "frame_start"}
    images, times = [], []
    for frame in range(first, last + 1, step):
        with np.load(root / f"frame_{frame:06d}.npz", allow_pickle=False) as arrays:
            message = deserialize_message(arrays["ros_rgb"].tobytes(), Image)
            value = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.width, 3)
            if message.encoding == "rgb8":
                value = cv2.cvtColor(value, cv2.COLOR_RGB2BGR)
            file = temp / f"{frame:06d}.png"
            if not cv2.imwrite(str(file), value):
                raise ValueError("video input PNG write failed")
        stamp = starts[frame]["rgb_stamp"]
        times.append(stamp["sec"] + stamp["nanosec"] / 1e9)
        images.append(file)
    lines = ["ffconcat version 1.0"]
    for i, file in enumerate(images):
        lines.append(f"file '{file.resolve()}'")
        if i + 1 < len(images):
            lines.append(f"duration {max(0.001, times[i+1]-times[i]):.9f}")
    listing = temp / "inputs.ffconcat"
    listing.write_text("\n".join(lines) + "\n")
    subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-n", "-f", "concat", "-safe", "0",
                    "-i", str(listing), "-vsync", "vfr", "-c:v", "libx264", "-crf", "22",
                    "-pix_fmt", "yuv420p", str(output)], check=True)


if __name__ == "__main__":
    raise SystemExit(main())
