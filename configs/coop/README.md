# D1 configuration contract

`stages.json` fixes this delivery to the user-authorized D0 supplement plus D1.
The research branch and pinned original baseline remain unchanged. Stop after
verified remote delivery; no D2, training or default-branch merge is authorized.

The previous D0 configuration is preserved in commit f601f2d4. Its immutable
source hashes are read from that commit by the full audit. New sensor alignment
uses exact-first pairing, a 10 ms tolerance, <=40 ms pose bracket and reset epoch
isolation; old E0's 50 ms pairing remains only as a legacy comparison.

Physical camera profiles, half-pixel centers and the 0.1 m mount are distinct from
the frozen network-equivalent K=160/zero-translation decoder. `legacy_recorded_pose`
is explicitly named; default decoding requires capture-aligned pose. Evaluation
truth is not a policy/synchronizer/adapter payload. All new runs require fresh
output directories and external storage. See delivery/D1/configs and reproduction.
