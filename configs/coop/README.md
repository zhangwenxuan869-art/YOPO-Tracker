# D0 configuration contract

`stages.json` fixes the active delivery to D0, the upstream SHA, research branch,
minimum evidence, and stop rule. It does not authorize D1 or a default-branch merge.

`experiments.baseline_probe` requires `--repo` to point at the clean, pinned
official checkout. It rejects a different HEAD, tracked changes, or a different
weight blob. Pointing it at the subsequently committed research checkout will
correctly fail this check.

The official `test_yopo_ros.py` settings are used unchanged through `runpy`. The
A/B tool reads the original literal settings with AST and changes neither model
nor selection logic. Runtime isolation uses a separate ROS domain, local TCP,
and an external data/build/cache directory. These shell settings are documented
in the reproduction instructions.

All generated session directories must be new. The recorder stops between full
callbacks at `--max-frames`; it never retries NMS, EKF, or publication to obtain a
diagnostic. CUDA tensor copies and disk IO affect latency. `--compressed` further
increases CPU overhead and is off by default. Session validation fails on missing
frames, hash/shape/finite-value errors, duplicate NMS calls, missing commands or
reset, and incomplete shutdown.

The 100-sample archive is a lossless audit subset. Its full event logs reference
additional local frames not included in the archive. It supports independent
network-input inspection; it does not claim a complete stateful episode replay.
