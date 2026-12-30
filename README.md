# rf2o_laser_odometry

Estimation of 2D odometry based on planar laser scans. rf2o is a fast and precise method to estimate the planar motion of a lidar from consecutive range scans. Useful for mobile robots with inaccurate wheel odometry.

For every scanned point we formulate the range flow constraint equation in terms of the sensor velocity, and minimize a robust function of the resulting geometric constraints to obtain the motion estimate. Conversely to traditional approaches, this method does not search for correspondences but performs dense scan alignment based on the scan gradients, in the fashion of dense 3D visual odometry.

The very low computational cost (0.9 milliseconds on a single CPU core) together whit its high precision, makes RF2O a suitable method for those robotic applications that require planar odometry.

For a full description of the algorithm, please refer to: **Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach. ICRA 2016** Available at: http://mapir.uma.es/papersrepo/2016/2016_Jaimez_ICRA_RF2O.pdf

## Thornbots fork and usage

This fork looks up the lidar's TF at every scan stamp, so the lidar can ride a moving head. It also publishes
real covariances and match quality, can hold the heading fixed, can use wheel odometry as a motion prior, and
can anchor a parked robot.

On the robot, [sentry_localization](../sentry_localization/README.md) launches and tunes it. Don't run this
launch beside that one. Standalone, in the ROS container:

```bash
colcon build --packages-up-to rf2o_laser_odometry
source install/setup.bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
colcon test --packages-select rf2o_laser_odometry
```

It reads `/scan` and the TF from `base_link` to the scan frame, and publishes `/odom_rf2o` and
`odom->base_link` from zero. Parameters are declared in `src/CLaserOdometry2DNode.cpp`; their effects are
explained in [rf2o tuning](../sentry_localization/README.md#configrf2oyaml).

## Scan format

The first scan with any returns fixes the angular grid. Later scans must have exactly the same range count,
`angle_min`, `angle_max` and `angle_increment`; others are skipped with a warning. Bearings must increase and
be centred on zero, or rf2o logs an error and never starts. The sentry's lidar driver needs `angle_compensate:
true` for this.

## Startup and waiting

- When `init_pose_from_topic` and `odom_prior_topic` are the same topic, the first scan starts at that
  odometry's pose at the scan's stamp. A different init topic gives its first pose as the origin; an empty one
  starts at zero.
- Scans wait in order for TF and odometry at their stamps. After 1 s of newer scans one runs without the
  prior, or on the latest TF within `max_extrinsic_age`. So a dead `/odom` adds about 1 s of latency instead
  of stopping rf2o.
- A clock that jumps back over 1 s clears the history and continues from the last pose.
- A failed match with no wheel fallback leaves pose, scan, extrinsic and stamp at the last accepted scan. The
  next match spans the whole gap.

## Parked reference scans

With `reference_scans`, a parked robot's scans match one anchor scan instead of the scan before, so match
noise doesn't add up. Parked means `odom_prior_topic` stayed within `reference_still_distance` for
`reference_still_time`.

- Odometry only decides when to anchor. The match still measures motion, so a shove with the wheels held shows
  up.
- The anchor is dropped when rf2o has moved `reference_max_offset`, when odometry moves, or on a match that
  isn't good. It is renewed at 90% of `reference_max_age` and never used after it.
- Anchored steps under 8 mm are averaged with the previous published position, which lags output by one scan.
  Only published pose and twist are smoothed. Anchors and matching must keep using the raw pose, or the lag
  accumulates.
- Anchored warping uses linear weights; upstream's squared weights read short moves short.

## Odometry restarts

An MCB reboot restarts `/odom` at zero wherever the robot is. `reject_odom_steps` (on by default) treats a
change between two odometry messages as a new origin, not motion, when either

- the topic was silent for at least 0.5 s and returns within 5 cm of zero, over 10 cm from where it was; or
- the step is more than `v*T + a*T*T/4`. `v` is the higher reported speed, `a` the sentry firmware's 0.9 g
  tyre grip, and `T` the message gap plus 0.5 s.

rf2o then drops its odometry history and anchors, and matches without a prior until the new odometry covers a
scan. If the last accepted scan is over 0.5 s old it holds its pose, so motion no scan saw is lost until AMCL
corrects it. It logs `/odom stepped`.

It misses a restart after under 0.5 s of silence with a small step, and one after a longer silence whose first
message is already 5 cm or more from zero. Real motion that ends within 5 cm of zero after 0.5 s of silence
reads as a restart.

## Extrinsic lookahead

Two parameters are for the lockstep simulation only:

- `extrinsic_lookahead_s` makes a scan wait for TF this far past its stamp. Otherwise a scan stamped exactly
  on a TF sample gets a result that differs by about 1e-13, depending on whether the next sample has arrived.
- `reliable_scans` subscribes reliably and transient-local, and needs a publisher that is too. One lost scan
  would stop the simulation.

## Warning logs

Repeated warnings log at once, then at most every 5 s per kind, with a lifetime `total`.
`<odom_topic>/quality` carries the same counts as `warning_total: <id>` and `matcher_warning_total: <id>`.

## Constraints

- `test/ee3ff63_poses.txt`: a recorded run that must reproduce with `reference_scans` off, and on while never
  parked. Regenerate it only for an intended change to scan-to-scan matching.
- `CMakeLists.txt`: the ROS tests stay in separate executables. Together they create so many nodes and TF
  listeners that they time out.
