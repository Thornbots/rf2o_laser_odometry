# rf2o_laser_odometry

Fork of MAPIRlab's rf2o: keep the diff to upstream small, and leave upstream's comments and formatting alone.
Read the [README](README.md) before changing matching or grading. The robot's values are in
`../sentry_localization/config/rf2o.yaml`.

- These differences from upstream are deliberate: live head extrinsics, matching at scan stamps, real
  covariances, `fixed_heading`, `odom_prior_topic`, parked reference scans, restart detection, and nothing
  republished after a failed match.
- Grade matches only on the matcher's evidence, never on agreement with wheel odometry: wheels slip.
- Tests need noisy synthetic scans. Identical noiseless scans give zero derivatives and NaN weights.
