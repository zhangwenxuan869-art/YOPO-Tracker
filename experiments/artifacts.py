"""Create/verify a small stage evidence manifest. This does not grant stage acceptance."""
import argparse
import json
from pathlib import Path

from experiments.baseline_probe import sha256, write_json


def manifest(root):
    root = Path(root).resolve()
    entries = []
    for path in sorted(root.rglob("*")):
        if path in {root / "artifacts.json", root / "SHA256SUMS"}:
            continue
        if path.is_symlink():
            raise ValueError(f"stage evidence must not be a symlink: {path}")
        if path.is_file():
            entries.append({"path": str(path.relative_to(root)), "bytes": path.stat().st_size,
                            "sha256": sha256(path)})
    return entries


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("create", "verify"))
    parser.add_argument("--stage-dir", required=True)
    args = parser.parse_args(argv)
    root = Path(args.stage_dir).resolve()
    if args.mode == "create":
        entries = manifest(root)
        write_json(root / "artifacts.json", {"schema": 1, "files": entries,
                   "acceptance": "See ../TASK_STATE.json and reports/stage_report.md; integrity is not acceptance"})
        entries += [{"path": "artifacts.json", "bytes": (root / "artifacts.json").stat().st_size,
                     "sha256": sha256(root / "artifacts.json")}]
        (root / "SHA256SUMS").write_text("".join(f"{e['sha256']}  {e['path']}\n" for e in entries))
        print(f"manifested {len(entries)} files")
        return 0
    saved = json.loads((root / "artifacts.json").read_text())["files"]
    if manifest(root) != saved:
        raise ValueError("stage evidence changed, is missing, or has unexpected files")
    expected = "".join(f"{e['sha256']}  {e['path']}\n" for e in saved)
    expected += f"{sha256(root / 'artifacts.json')}  artifacts.json\n"
    if (root / "SHA256SUMS").read_text() != expected:
        raise ValueError("checksum list does not match manifest")
    print(f"verified {len(saved) + 1} files")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
