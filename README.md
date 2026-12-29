# rf2o_laser_odometry

The first scan with any returns fixes the matcher's angular grid; blank ones
before it are skipped. Later scans must have the
same range count, `angle_min`, `angle_increment` and `angle_max` (exact
message values). A mismatch is skipped with a throttled warning before
mapping ranges or updating scan history, timestamps, priors or published
odometry. Configure the driver to provide a fixed grid; the sentry launch
enables angle compensation for this reason. Bearings must increase and be
centred on zero, to within half an increment: the matcher uses only their span.
Any other grid logs an error and never initializes.

`reference_scans` (off by default) stops a parked robot's pose integrating
scan-to-scan match noise. Parked means `odom_prior_topic` has stayed within
`reference_still_distance` for `reference_still_time`; until then, and as
soon as odom moves, rf2o matches scan to scan as usual. While parked, a good
match is kept as the single reference for that park. Each later scan matches
it, prewarped through the stamped head extrinsics and odometry seed before
solving residual robot motion. This covers continuous full turns without
switching between drifting head-angle chains. Anchors refresh at 90% of
`reference_max_age` (7.5 s), using the accepted anchored pose, and cannot
be selected after the deadline even following a scan interruption. References drop
once rf2o's pose is `reference_max_offset` from where they were taken, and
all drop on a degraded or failed match. Odom only picks the reference: the match still
measures any motion from it, so a shove with the wheels held shows up.
Anchored raw increments below the tuned 8 mm threshold average the new match
and previous published position with the tuned equal (0.5) weights to suppress angular rebinning and transient occlusion noise.
This adds one scan of lag at low constant speed; larger shoves retain their
full increment. Only published pose and twist are smoothed; raw robot/laser
poses seed the chain and each new anchor, so reanchoring cannot accumulate
this lag. Anchored range warping uses linear interpolation weights to avoid
the short-translation bias of upstream squared weights. Consecutive-scan
warping retains its existing weights. It does not freeze wheel-slip motion.
Reference tolerances must be finite and positive. A park uses one anchor at
every angle; creation and refresh require an exact stamped extrinsic.
Match speed limits use consecutive raw accepted robot poses. Published
robot-frame x/y/yaw twist uses consecutive output poses and scan stamps,
independently of anchor age.

Estimation of 2D odometry based on planar laser scans. rf2o is a fast and precise method to estimate the planar motion of a lidar from consecutive range scans. Useful for mobile robots with inaccurate wheel odometry.

For every scanned point we formulate the range flow constraint equation in terms of the sensor velocity, and minimize a robust function of the resulting geometric constraints to obtain the motion estimate. Conversely to traditional approaches, this method does not search for correspondences but performs dense scan alignment based on the scan gradients, in the fashion of dense 3D visual odometry.

The very low computational cost (0.9 milliseconds on a single CPU core) together whit its high precision, makes RF2O a suitable method for those robotic applications that require planar odometry.

For a full description of the algorithm, please refer to: **Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach. ICRA 2016** Available at: http://mapir.uma.es/papersrepo/2016/2016_Jaimez_ICRA_RF2O.pdf

## Thornbots fork and usage

This fork matches each scan at its timestamp using live lidar-to-base TF, so a
moving head is supported. It publishes estimated covariances and match-quality
diagnostics, supports a fixed-heading base and an odometry prior, and can retain
parked reference scans. A failed match is not republished as a new measurement;
confidence grading uses matcher evidence, not agreement with wheel odometry.
See [localization tuning](../sentry_localization/README.md#configrf2oyaml).

In the ROS container, from the workspace after sourcing ROS:

```bash
colcon build --packages-up-to rf2o_laser_odometry
source install/setup.bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
```

The standalone launch expects `/scan` and TF from `base_link` to the scan
frame, publishes `/odom_rf2o` and `odom->base_link`, and starts at zero. Avoid
running a second TF publisher for that edge. For the robot use
[the localization launch](../sentry_localization/README.md#contract-with-thornbots_pkg),
which configures frames, prior, and fusion; do not launch both instances.

Parameters are declared in `src/CLaserOdometry2DNode.cpp`; their defaults are
there, and the robot's overrides are in `sentry_localization/config/rf2o.yaml`.

- `laser_scan_topic`, `odom_topic`, `base_frame_id`, `odom_frame_id`,
  `publish_tf`, `init_pose_from_topic`: input, output, TF and initial pose.
- `fixed_heading`, `odom_prior_topic`: constrain heading and provide the
  scan-time motion prior and failed-match fallback.
- `position_covariance`, `yaw_covariance`, `linear_velocity_covariance`,
  `angular_velocity_covariance`: published variance floors.
- `confidence_enabled`, `min_valid_fraction`, `fail_valid_fraction`,
  `max_match_sigma`, `max_speed`, `max_extrinsic_age`: match grading and
  extrinsic freshness thresholds. `degraded_position_variance`,
  `failed_variance_rate`, `max_failed_variance`, and `recovery_matches`
  control uncertainty during degradation and recovery. Diagnostics appear on
  `<odom_topic>/quality`.
- `max_good_speed` (0: off): keep a match between `max_speed` and this speed if
  every other check grades it good; otherwise it fails as before.
- `reject_odom_steps`: see [odometry restarts](#odometry-restarts).
- `reference_scans`, `reference_max_offset`, `reference_still_distance`,
  `reference_still_time`, `reference_max_age` (7.5 s): parked reference anchor
  and its limits, described above.

## Scan-time startup

When `init_pose_from_topic` and `odom_prior_topic` name the same nonempty
odometry topic after ROS namespace resolution and remapping, the first
accepted scan initializes from its interpolated odometry pose at that scan's
stamp. A distinct init topic keeps its first
latched pose as the explicit origin; an empty init topic starts at zero.

Scans wait in arrival order for scan-time TF and, when configured, odometry
coverage. The executor retries without blocking subscriptions. After
initialization a scan waits until scans 1 s newer queue: it then runs
without the odometry prior, or on the latest TF within `max_extrinsic_age`
(older is skipped as `extrinsic_stale` when `confidence_enabled`), so a
stalled `/odom` or joint stream degrades instead of stopping rf2o. A dead
`/odom` therefore adds approximately 1 s of scan-time latency. The queue
holds at most 100 scans and two seconds of scan stamps, dropping the oldest
on overflow; scans older than available odometry history are discarded.
Odometry endpoints are never held beyond their stamps. The previous matched
odometry pose is retained for fallback across a dropped-scan gap. Duplicate
and slightly reordered scan/odometry stamps are ignored. A backward jump over
1 s resets scan/odometry history and parked references, logs a warning, and
initializes at the new scan time from the last accepted rf2o pose. The topic
origin is used only for first initialization. During recovery, stamps more
than 1 s ahead of clock progress from the reset are discarded until the
retired epoch has elapsed, preventing delayed old messages from resetting
the pose history again. Invalid solves and covariances fail
before updating the pose.

Initialization builds the first scan's pyramid. If a later match fails and
wheel fallback cannot advance the pose, its candidate pyramid is discarded.
The accepted pose, scan, head extrinsic, timestamp and cached odometry pose
remain together; recovery spans the full interval from that reference.

## Odometry restarts

An MCB reboot restarts `/odom` at zero wherever the robot is. rf2o used to take that
as motion, both as the scan-match prior and when a failed match fell back to it.
`reject_odom_steps` (default true) treats a change between consecutive
`odom_prior_topic` messages as a new origin when, by message stamps, either

- the topic was silent for 0.5 s or more and returns within 5 cm of zero, over 10 cm
  from where it was; or
- the step exceeds `v*T + a*T*T/4`: the higher speed the two messages report, plus
  speeding up and braking between them at `a` = 8.83 m/s^2. That is the sentry
  firmware's 0.9 g tyre grip (`COF_WHEEL`). `T` is the message gap plus the 0.5 s for
  which the firmware sends one pod position as live.

Elapsed time at top speed cannot find a reboot: at 5.25 m/s
(`MAX_LINEAR_SPEED`), 3.5 s of silence allows 18 m. A spin limit would do nothing:
`/odom` yaw is fixed, and 12 rad/s for 0.5 s exceeds half a turn.

rf2o then drops the old odometry history and parked references, matches the queued
scans without a prior, and uses the new odometry from its first covered scan. If the
last accepted scan is over 0.5 s old it holds its pose and starts from the next scan
instead, so motion no scan saw is lost until AMCL corrects it. Each restart
logs `/odom stepped` and counts as `odom_step`.

Not detected: a restart after under 0.5 s of silence whose step stays inside the second limit
(0.6 m parked without a gap, 3 m at 2 m/s after 0.3 s); and a restart after a longer
silence whose first message is already 5 cm or more from raw zero, as when the robot was
still rolling, because the second limit alone allows 8 m after 1 s at 2 m/s. Real motion
that ends within 5 cm of raw zero after 0.5 s or more of silence reads as a restart.

## Extrinsic lookahead

`extrinsic_lookahead_s` (default 0, simulation only) makes a scan also wait
for TF this far past its stamp. A scan stamped exactly on a TF sample gets
that sample if no newer one has arrived, but tf2's interpolation at ratio 0
(1 ulp off in the quaternion product) if one has, so the laser extrinsic, and
every pose after it, depended on message timing at about 1e-13. Waiting for a
newer sample makes the second case the only one. The lockstep simulation sets
0.001 s, which needs at most the next head sample.

`reliable_scans` (default false, simulation only) subscribes to the scan
reliably and transient-local, so it needs a transient-local publisher. The
lockstep simulation waits for every scan's quality grade, so a scan the default
best-effort reader dropped under CPU load, or one sent before discovery matched
the reader, stopped it.

## Warning logs

Repeated scan-gap, eigensolver, geometry, queue, TF, failed-match and missing-prior
warnings log their first occurrence immediately, then at most once per five
seconds per warning kind and node instance. A steady clock keeps this working
with paused simulation time. Each log includes its lifetime `total`; suppressed
occurrences still increment the counter. The next published `<odom_topic>/quality`
also carries `warning_total: <id>` and `matcher_warning_total: <id>` counters.
Stable node IDs are `scan_queue`, `tf_lookup`, `scan_gap`, `failed_match`,
`missing_prior`, `unsupported_grid`, `blank_first_scan` and `odom_step`; matcher IDs are `scan_geometry` and `eigensolver`. IDs remain
independent of message wording and printf arguments.

The default-off regression replays 201 noisy scans with translation and a
moving head against `test/ee3ff63_poses.txt`, recorded using the startup-only
implementation at commit `ee3ff6393b626bbcbe17fd821aa1d14f6b489726` (#16).
The same stream with references enabled but never parked must match it too.
The fixture records x, y and yaw; the test constructs the scan stream and
requires every accepted pose to agree within 10 micrometres and 0.1 microradian.
FMA-contracting builds (aarch64) reproduce the recording to 0.1 micrometre;
x86-64 builds drift from it by a few micrometres over the stream.

The registered unit tests run with `colcon test --packages-select
rf2o_laser_odometry`, without GTest sharding. Startup, reference motion,
reference lifecycle, clock-reset and odometry-reset regressions use separate executables
with 120-second CTest limits. This bounds per-process ROS/DDS and TF-listener
construction churn; the matcher tests remain in their own executable.
