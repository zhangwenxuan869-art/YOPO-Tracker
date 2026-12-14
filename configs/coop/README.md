# D2 configuration contract

The original E0 source and weights are pinned and preserved. D2 adds tagged
capture-aligned input/result lifetimes, three private original callbacks and a
common future activation boundary. Native camera mount forward0.16m and measured
physical intrinsics remain distinct from the original learned body-equivalent
K=160/zero-translation output semantics. The D1 z=0.1m geometric fixture is a
separate profile. Bare numeric Pose is only explicit legacy compatibility.

All four GPU backends use FP32 and TF32 off. S1/S3/P3 meet the fixed-input raw
output tolerance; B3 does not (three repeatable samples), so it is not admitted.
The original tolerance is unchanged. Real-time and stable-tracking gates failed;
see delivery/D2/configs/algorithm.json and complete positive/negative results.
No fusion, peer guidance, joint planning, training or D3 execution is included.
All runs require new external output directories. Stop after verified research
branch delivery and user review; the next state is D2_REVIEW, not automatic D3.
