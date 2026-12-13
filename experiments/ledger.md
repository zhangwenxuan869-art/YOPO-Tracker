# Experiment ledger

## D0 — 2026-12-13, Asia/Shanghai

Parent/base: `d313f8610195dc986caceff7a3616f63d7e6f31f`.
Branch: `feature/multi-uav-cooperative-tracking`.

Official scene: v0.1.0-alpha, standard Tracker asset, 318,122,642 bytes;
SHA-256 `b39ffdaabdc0f9c94bc245b73254bf34229882cbffccca7c3febbab83db8eec1`.
All 177 existing simulator files match, with no extra files. This identity was
verified after the initial recordings; their original bytes were retained.

| Session | Policy frames | Published commands | Reset | Purpose |
|---|---:|---:|---:|---|
| official_take01 | 900 | 847 | 1 | Fixed goals, motion, turn, original long-tail failures |
| official_respawn | 900 | 1,669 | 1 | User's Unity Respawn; observer-only independent truth |
| official_sweep | 1,499 | 2,823 | 1 | Fixed lateral goals; visually confirmed tree occlusion |
| observer_ab_full | 299 / 300 callbacks | 370 compared | Replayed | Fixed-input observation perturbation; independent ROS domain |

Total main-session raw callbacks: 3,300; complete policy frames: 3,299. One
callback correctly waited for odometry. No frame was fabricated to fill the count.

Observer A/B: five outputs, NMS and command bytes match; original P95 7.177 ms,
observed P95 16.085 ms. This includes recorder IO, and is not live bridge throughput.

First prototype capture was interrupted during a frame and is rejected by the
validator. An early frame-limit test blocked on shutdown inside a ROS callback;
shutdown was moved outside the callback and a regression test added. These failed
prototypes remain local evidence and are excluded from the passing sessions.

Final reports, raw metric CSVs, short sensor videos and 100 lossless review samples
are indexed in `delivery/D0`. Full original sessions/build/cache remain on the
external disk. No optimizer update, cooperative algorithm or D1 experiment ran.

Push is allowed only after the D0 materials/acceptance checks. After verified
push, stop and wait for explicit user resume.
