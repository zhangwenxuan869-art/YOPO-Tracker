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

## D0 supplementary re-audit and D1

Parent f601f2d4e920e66b6dba0234dd32f481e3d05107; baseline d313f861.
Original D0 entry/files above are retained as historical evidence. Its clock A/B
hook targeted Torch decorator globals and did not freeze the underlying wall
clock; the supplement corrects that limitation using inspect.unwrap and full
clock-call recording. 601 abnormal starts, 593 RGB-D skews and two reset mixtures
are independently confirmed from all 3300 callbacks. Historical missing truth
and callback ordering are not fabricated.

Three new clean sessions replay 798/648/549 actual command bytes continuously.
The explicit Unity per-frame clock variant is separately hashed; the rejected
per-call clock experiment and failed capture prototypes remain local. Main new
episode: 300/300 GT coverage, 531 exact strict pairs, 120 real CUDA forwards zero
error, max readiness age389.442ms retained. 100 reselected original frames, seven
continuous windows, full callback trace and all six ranges plus clock contrast
are packaged. Range analysis is one correlated run/view per range, no universal
operating limit or accuracy improvement claim.

D1: seeds4101/4102/4103, 100Hz physics/50Hz held control/20Hz camera; 12 real Bullet
planes, six marker probes plus slanted-wall test. M08 all3299 frames/49485 grids
exact, P95~0.338ms. 52 pytest passes, no skipped hardware gates. Original YOPO,
weights, CPP/ROS bridge and delivery/D0 unchanged. No optimizer, D2 or three-agent
closed loop. Stop after verified feature-branch delivery and wait for review.

## D2 — 2026-12-15 review delivery, Asia/Shanghai

Parent d3769b6442339d77e355c9946ad0f359a2545d70; baseline d313f861.
Previous D0/D1 entries are retained as historical records. Independent same-epoch
re-audit corrects D1 target coverage to298/300, robot299/300, common298/300 and
strict valid pairs530 (old531 included a389ms stale start). Full arrival/pose/hash/
rejection index and disputed raw CDR are provided. Fixed D1 probes reproduce skew,
foreign-pose/result, preload, sequence-reuse and unbounded-metadata counterexamples.

Native shared-world three-source independent loops: all4 modes each5x220s plus
S3 actual1800s runtime. Valid starts and all failure phases retained. At leastone
true three-source visual control path is demonstrated, but real-time budgets and
stable tracking fail. Future activation100ms/deadline90ms, captured observation
fresh75ms, derived-result entry100ms, body forecast<=150ms explicitly named.
Original EKFdt1/30 is not relabelled real wall blind time. No unique NN failure
cause or cooperative gain is inferred from these integration runs.

Same2200genuine triplets, each4 modes5x(200warm+2000stable), balanced fixed-input
order. External data hash-checked and preloaded to volatile RAM before timing.
S1/S3/P3 raw/mask/choice checks pass. B3 original tolerance fails3/6600 eachrepeat,
with zero fixed-history mask/choice flips:3unique cases repeated5times, not15
independent cases. FP64 diagnosis supports accumulation rounding; deterministic
cuDNN still fails. B3 is NOT admitted, downstream batch acceptance checks deferred.

77 pytest passes; all3299legacyframes/49485grids exact. Six recorded-output source
prefixes reproduce actual command bytes continuously; three actual-GPU prefixes
compare213forwards and2874commands within fixed numerical tolerance. No recorded
frame checkpoint restoration. Native397files differ only by declared observation
instrumentation; actual software-world geometry, peer occlusion and nonzero
attitude fixture verified. No physical contact validation or hardware exposure
metrology claim. Full original metadata and exact callback prefixes are archived;
full long-run pixels remain external with a32-group source-keyed review subset.

Delivery is evidence for review, not all-gates acceptance. No D3, fusion, guidance,
joint selector or optimizer run. Stop after remote verification and await user.
