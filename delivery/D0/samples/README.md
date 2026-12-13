# D0 lossless review subset

`d0_review_100.tar.xz` contains 100 original NPZ files sampled from the three
official sessions, together with their full event/evaluation JSONL logs.

- Archive bytes: **40,714,388**.
- SHA-256: `60bec3c76b11d2509d77c2dccb9fda2b2e61ba46a90747909ede9ae526ac91cb`.
- Manifest comes first. Every member has a size/hash; NPZ bytes are unchanged.
- Sampling includes detection transitions and reset neighbors, then fills across
  the session deterministically. These are audit samples, not training data.
- Full event logs also reference unsampled frames. Do not run the complete-session
  validator or claim full stateful replay from this sparse package.
- Individual files preserve real raw ROS RGB/depth/odometry, preprocessed inputs,
  five policy outputs, NMS inputs/receipts and captured state arrays. Load NumPy
  files with `allow_pickle=False`.
- Full original sessions remain on the external project disk and can regenerate
  the package using `experiments.baseline_review create`.

```bash
python -m experiments.baseline_review verify --archive delivery/D0/samples/d0_review_100.tar.xz
tar -tJf delivery/D0/samples/d0_review_100.tar.xz
```

For a separate audit, extract in a new empty directory and check `manifest.json`
against file sizes/SHA-256. Do not unpack over any existing experiment directory.
