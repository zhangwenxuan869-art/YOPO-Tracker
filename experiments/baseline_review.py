"""Create/verify a lossless D0 review subset, preserving original NPZ bytes.

This is a sampled audit package, not a replacement for the full original session.
Full event/evaluation logs are included; missing unsampled raw frames are explicit.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import tarfile

from experiments.baseline_probe import BASE_SHA, OUTPUT_NAMES, SIM_SHA256, sha256


def select_frames(events, count):
    frames = [e for e in events if e["kind"] == "frame_complete" and e["has_policy"]]
    if len(frames) < count:
        raise ValueError("not enough real policy frames")
    required = {0, len(frames) - 1}
    resets = [e["seq"] for e in events if e["kind"] == "reset"]
    for seq in resets:
        i = next((i for i, e in enumerate(frames) if e["seq"] > seq), len(frames) - 1)
        required.update(k for k in (i - 2, i - 1, i, i + 1, i + 4, i + 8) if 0 <= k < len(frames))
    previous = None
    for event in (e for e in events if e["kind"] == "nms"):
        if previous is not None and event["have_target"] != previous["have_target"]:
            i = next((i for i, e in enumerate(frames) if e["frame"] == event["frame"]), 0)
            required.update(k for k in (i - 1, i, i + 1) if 0 <= k < len(frames))
        previous = event
    selected = sorted(required)[:count]
    for i in (round(k * (len(frames) - 1) / max(1, count - 1)) for k in range(count)):
        if len(selected) == count:
            break
        if i not in selected:
            selected.append(i)
    for i in range(len(frames)):
        if len(selected) == count:
            break
        if i not in selected:
            selected.append(i)
    return [frames[i] for i in sorted(selected)]


def create(recordings, destination, count=100):
    destination = Path(destination)
    if destination.exists():
        raise FileExistsError(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    entries, sources = [], []
    for index, root in enumerate(map(Path, recordings)):
        events = [json.loads(s) for s in (root / "events.jsonl").read_text().splitlines()]
        quota = count // len(recordings) + int(index < count % len(recordings))
        samples = select_frames(events, quota)
        label = root.name
        sources.append({"label": label, "original_policy_frames": sum(
            e["kind"] == "frame_complete" and e["has_policy"] for e in events),
            "selected_frames": [e["frame"] for e in samples]})
        for e in samples:
            path = (root / e["file"]).resolve()
            if path.parent != root.resolve() or sha256(path) != e["sha256"]:
                raise ValueError("source frame integrity failed")
            entries.append((path, f"{label}/{path.name}", True))
        for name in ("events.jsonl", "evaluation.jsonl"):
            path = root / name
            if path.exists():
                entries.append((path, f"{label}/{name}", False))
    manifest = {"schema": 1, "type": "sampled_lossless_D0_audit", "base_sha": BASE_SHA,
                "standard_release_sha256": SIM_SHA256, "sample_count": count, "sources": sources,
                "scope": "Exact original NPZ bytes. Event logs reference unsampled frames too. "
                         "Replay individual network inputs; full-session stateful replay needs the full source session.",
                "files": [{"path": name, "bytes": path.stat().st_size, "sha256": sha256(path),
                           "sample": sample} for path, name, sample in entries]}
    data = (json.dumps(manifest, indent=2) + "\n").encode()

    def info(name, size):
        value = tarfile.TarInfo(name)
        value.size, value.mode, value.mtime = size, 0o644, 0
        return value

    with tarfile.open(destination, "w:xz", preset=6) as archive:
        archive.addfile(info("manifest.json", len(data)), io.BytesIO(data))
        for path, name, _ in entries:
            with path.open("rb") as stream:
                archive.addfile(info(name, path.stat().st_size), stream)
    return verify(destination)


def verify(path):
    import numpy as np
    seen, count = set(), 0
    with tarfile.open(path, "r|xz") as archive:
        first = archive.next()
        if first is None or first.name != "manifest.json" or first.size > 1024 * 1024:
            raise ValueError("review manifest must be first")
        manifest = json.load(archive.extractfile(first))
        expected = {e["path"]: e for e in manifest["files"]}
        for member in archive:
            if member.name == "manifest.json":
                continue
            name = PurePosixPath(member.name)
            if not member.isfile() or name.is_absolute() or ".." in name.parts or member.name in seen:
                raise ValueError("unsafe or duplicate archive member")
            entry = expected.get(member.name)
            if entry is None or member.size != entry["bytes"] or member.size > 32 * 1024 * 1024:
                raise ValueError("unexpected archive member")
            data = archive.extractfile(member).read()
            if hashlib.sha256(data).hexdigest() != entry["sha256"]:
                raise ValueError("review member checksum failed")
            seen.add(member.name)
            if entry["sample"]:
                with np.load(io.BytesIO(data), allow_pickle=False) as arrays:
                    required = {"ros_rgb", "ros_depth", "ros_odom", "input_rgbd", "input_obs"}
                    required.update(f"output_{k}" for k in OUTPUT_NAMES)
                    if not required <= set(arrays.files):
                        raise ValueError("review sample lacks raw inputs or five outputs")
                    if any(not np.isfinite(arrays[k]).all() for k in arrays.files):
                        raise ValueError("nonfinite review array")
                count += 1
        if seen != set(expected) or count != manifest["sample_count"]:
            raise ValueError("review subset incomplete")
    return {"status": "REVIEW_INTEGRITY_PASS", "samples": count,
            "bytes": Path(path).stat().st_size, "sha256": sha256(path),
            "full_session_replay": False}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("create", "verify"))
    parser.add_argument("--archive", required=True)
    parser.add_argument("--recording", action="append", default=[])
    args = parser.parse_args(argv)
    if args.mode == "create" and not args.recording:
        parser.error("create requires --recording")
    result = create(args.recording, args.archive) if args.mode == "create" else verify(args.archive)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
