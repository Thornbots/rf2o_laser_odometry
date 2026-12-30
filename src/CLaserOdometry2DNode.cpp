/** ****************************************************************************************
*  This node presents a fast and precise method to estimate the planar motion of a lidar
*  from consecutive range scans. It is very useful for the estimation of the robot odometry from
*  2D laser range measurements.
*  This module is developed for mobile robots with innacurate or inexistent built-in odometry.
*  It allows the estimation of a precise odometry with low computational cost.
*  For more information, please refer to:
*
*  Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach. ICRA'16.
*  Available at: http://mapir.uma.es/papersrepo/2016/2016_Jaimez_ICRA_RF2O.pdf
*
* Maintainer: Javier G. Monroy
* MAPIR group: https://mapir.isa.uma.es
*
* Modifications: Jeremie Deray & (see contributons on github)
******************************************************************************************** */

#include "rf2o_laser_odometry/CLaserOdometry2DNode.hpp"

using namespace rf2o;

CLaserOdometry2DNode::CLaserOdometry2DNode(const rclcpp::NodeOptions &options)
  : Node("CLaserOdometry2DNode", options)
{
  RCLCPP_INFO(get_logger(), "Initializing RF2O node...");

  // Read Parameters
  //----------------
  this->declare_parameter<std::string>("laser_scan_topic", "/scan");
  this->get_parameter("laser_scan_topic", laser_scan_topic);
  this->declare_parameter<std::string>("odom_topic", "/odom_rf2o");
  this->get_parameter("odom_topic", odom_topic);
  this->declare_parameter<std::string>("base_frame_id", "base_link");
  this->get_parameter("base_frame_id", base_frame_id);
  this->declare_parameter<std::string>("odom_frame_id", "odom");
  this->get_parameter("odom_frame_id", odom_frame_id);
  this->declare_parameter<bool>("publish_tf", true);
  this->get_parameter("publish_tf", publish_tf);
  this->declare_parameter<std::string>("init_pose_from_topic", "/base_pose_ground_truth");
  this->get_parameter("init_pose_from_topic", init_pose_from_topic);
  // true: the robot's yaw stays at its initial value (holonomic chassis
  // with a fixed heading); rf2o still solves for rotation, only the
  // accumulated heading is pinned.
  this->declare_parameter<bool>("fixed_heading", false);
  this->get_parameter("fixed_heading", rf2o_ref.fixed_heading);
  // Non-empty: seed each match with this Odometry topic's motion between
  // the two scans, in place of rf2o's constant-velocity guess, which reads
  // "stopped" at the start of every move and pulls the match short.
  this->declare_parameter<std::string>("odom_prior_topic", "");
  this->get_parameter("odom_prior_topic", odom_prior_topic);

  // Measurement uncertainty reported on the published Odometry (see
  // publish()). Defaults assume scan matching is noisier than wheel
  // encoders: 0.02m position and 0.05rad yaw standard deviation, squared
  // here into variances. Tune per robot/sensor via parameters rather than
  // editing these.
  this->declare_parameter<double>("position_covariance", 0.02 * 0.02);
  this->get_parameter("position_covariance", position_covariance);
  this->declare_parameter<double>("yaw_covariance", 0.05 * 0.05);
  this->get_parameter("yaw_covariance", yaw_covariance);
  this->declare_parameter<double>("linear_velocity_covariance", 0.05 * 0.05);
  this->get_parameter("linear_velocity_covariance", linear_velocity_covariance);
  this->declare_parameter<double>("angular_velocity_covariance", 0.1 * 0.1);
  this->get_parameter("angular_velocity_covariance", angular_velocity_covariance);

  // Match confidence. Off by default (upstream behaviour); the quality
  // topic is published either way. sentry_localization's rf2o.yaml has the tuned values.
  this->declare_parameter<bool>("confidence_enabled", false);
  this->get_parameter("confidence_enabled", confidence_enabled);
  this->declare_parameter<double>("min_valid_fraction", 0.5);
  this->get_parameter("min_valid_fraction", min_valid_fraction);
  this->declare_parameter<double>("fail_valid_fraction", 0.25);
  this->get_parameter("fail_valid_fraction", fail_valid_fraction);
  this->declare_parameter<double>("max_match_sigma", 0.01);
  this->get_parameter("max_match_sigma", max_match_sigma);
  this->declare_parameter<double>("max_speed", 6.0);
  this->get_parameter("max_speed", max_speed);
  max_good_speed = declare_parameter<double>("max_good_speed", 0.0);
  this->declare_parameter<double>("max_extrinsic_age", 0.1);
  this->get_parameter("max_extrinsic_age", max_extrinsic_age);
  // Simulation only (0 = off). A scan stamped exactly on a TF sample is
  // looked up exactly if no newer sample has arrived, but slerped at ratio 0
  // (1 ulp off) if one has, so the extrinsic depended on message timing.
  // Waiting for TF this far past the stamp makes both cases the second.
  this->declare_parameter<double>("extrinsic_lookahead_s", 0.0);
  this->get_parameter("extrinsic_lookahead_s", extrinsic_lookahead_s);
  // Simulation only: a lockstep chain waits for each scan's grade, so a scan
  // dropped under CPU load, or sent before discovery matched, would hold the sim.
  // Needs a transient-local scan publisher.
  const bool reliable_scans = this->declare_parameter<bool>("reliable_scans", false);
  this->declare_parameter<double>("degraded_position_variance", 0.1 * 0.1);
  this->get_parameter("degraded_position_variance", degraded_position_variance);
  this->declare_parameter<double>("failed_variance_rate", 0.05);
  this->get_parameter("failed_variance_rate", failed_variance_rate);
  this->declare_parameter<double>("max_failed_variance", 1.0);
  this->get_parameter("max_failed_variance", max_failed_variance);
  this->declare_parameter<int>("recovery_matches", 20);
  this->get_parameter("recovery_matches", recovery_matches);
  // Match a parked robot's scans against one anchor scan per park, so
  // scan-match noise stops integrating while it stays put. Parked:
  // odom within reference_still_distance for reference_still_time.
  this->declare_parameter<bool>("reference_scans", false);
  this->get_parameter("reference_scans", reference_scans);
  this->declare_parameter<double>("reference_max_offset", 0.02);
  this->get_parameter("reference_max_offset", reference_max_offset);
  this->declare_parameter<double>("reference_still_distance", 0.005);
  this->get_parameter("reference_still_distance", reference_still_distance);
  this->declare_parameter<double>("reference_still_time", 2.0);
  this->get_parameter("reference_still_time", reference_still_time);
  reference_max_age = declare_parameter<double>("reference_max_age", 7.5);
  for (double tolerance : {reference_max_offset,
                           reference_still_distance, reference_still_time, reference_max_age})
    if (!std::isfinite(tolerance) || tolerance <= 0.0)
      throw std::invalid_argument("reference tolerances must be finite and positive");
  reject_odom_steps = declare_parameter<bool>("reject_odom_steps", true);
  // Only an applied check may reject a match inside rf2o; otherwise the
  // quality topic reports what would have happened.
  if (confidence_enabled)
  {
    rf2o_ref.fail_valid_fraction = fail_valid_fraction;
    rf2o_ref.max_speed = max_speed;
    rf2o_ref.max_good_speed = max_good_speed;
    rf2o_ref.accept_fast = [this](const MatchQuality &q) {
      std::string reason;
      return classify(true, q, matchSigma(q), reason) == Tier::GOOD;
    };
  }

  // Init Publishers and Subscribers
  //---------------------------------
  buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
#ifdef RF2O_NODE_TEST
  // Tests feed buffer_ directly. The default listener thread can lose the
  // executor cancel() sent by a node destroyed before it starts spinning, so
  // ~TransformListener() joins forever (seen under CPU load in CI).
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_, this, false);
#else
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
#endif
  odom_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);
  odom_pub  = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 5);
  quality_pub = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(odom_topic + "/quality", 10);
  // Every scan is matched against the one before it, so queue a burst
  // (a sim running faster than real time) instead of dropping to the newest.
  auto laser_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
  if (reliable_scans) {laser_qos.keep_last(100).reliable().transient_local();}
  laser_sub = this->create_subscription<sensor_msgs::msg::LaserScan>(laser_scan_topic,laser_qos,
      std::bind(&CLaserOdometry2DNode::LaserCallBack, this, std::placeholders::_1));
  
  if (!odom_prior_topic.empty())
  {
    odom_prior_sub = this->create_subscription<nav_msgs::msg::Odometry>(odom_prior_topic, 50,
        std::bind(&CLaserOdometry2DNode::odomPriorCallBack, this, std::placeholders::_1));
  }

  // Initialize pose
  if (init_pose_from_topic != "")
  {
    initPose_sub = this->create_subscription<nav_msgs::msg::Odometry>(init_pose_from_topic,rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile(),
        std::bind(&CLaserOdometry2DNode::initPoseCallBack, this, std::placeholders::_1));
    GT_pose_initialized  = false;
  }
  else
  {
    // init to 0
    GT_pose_initialized = true;
    initial_robot_pose.pose.pose.position.x = 0;
    initial_robot_pose.pose.pose.position.y = 0;
    initial_robot_pose.pose.pose.position.z = 0;
    initial_robot_pose.pose.pose.orientation.w = 1;
    initial_robot_pose.pose.pose.orientation.x = 0;
    initial_robot_pose.pose.pose.orientation.y = 0;
    initial_robot_pose.pose.pose.orientation.z = 0;
  }

  // Init variables
  rf2o_ref.module_initialized = false;
  rf2o_ref.first_laser_scan   = true;
  pending_timer = create_wall_timer(std::chrono::milliseconds(10),
      std::bind(&CLaserOdometry2DNode::drainPendingScans, this));
}


/**
 * Matches every scan against the previous one as it arrives, so the node
 * keeps pace with the scan stream in any clock (a sim at 10x real time
 * included). The first scan initializes the module instead.
*/
void CLaserOdometry2DNode::LaserCallBack(const sensor_msgs::msg::LaserScan::SharedPtr new_scan)
{
  const int64_t stamp = rclcpp::Time(new_scan->header.stamp).nanoseconds();
  if (retiredClockStamp(stamp * 1e-9))
    return;
  if (newest_scan_stamp - stamp > 1000000000LL)
    resetClockHistory(stamp * 1e-9);
  if (stamp <= newest_scan_stamp ||
      (rf2o_ref.is_initialized() && !rf2o_ref.acceptsScanGeometry(*new_scan)))
    return;
  if (!rf2o_ref.is_initialized() && !rf2o_ref.supportsGrid(*new_scan))
  {
    if (warnings.shouldLog("unsupported_grid"))
      RCLCPP_ERROR(get_logger(), "Not initializing: scan bearings must increase and be centred on "
          "zero, got min=%.9g max=%.9g increment=%.9g; no odometry until they are",
          new_scan->angle_min, new_scan->angle_max, new_scan->angle_increment);
    return;
  }
  newest_scan_stamp = stamp;
  pending_scans.push_back(new_scan);
  // Bound both memory and scan-time latency while prerequisites catch up.
  while (pending_scans.size() > 100 ||
      (rclcpp::Time(pending_scans.back()->header.stamp) -
       rclcpp::Time(pending_scans.front()->header.stamp)).seconds() > 2.0)
  {
    RF2O_WARN(warnings, get_logger(), "scan_queue",
        "Pending scan queue full; dropping oldest scan");
    pending_scans.pop_front();
  }
  drainPendingScans();
}


bool CLaserOdometry2DNode::retiredClockStamp(double stamp)
{
  // During a rewind, delayed messages from the old epoch can look like a
  // forward jump, followed by another rewind. Bound new stamps by clock
  // progress from the reset, with the same 1 s tolerance as reset detection.
  if (reset_stamp < 0.0)
    return false;
  const auto now = get_clock()->now();
  reset_clock_time = std::min(reset_clock_time, now);
  const double elapsed = (now - reset_clock_time).seconds();
  return reset_stamp + elapsed < retired_epoch_end &&
      stamp > reset_stamp + elapsed + 1.0;
}


void CLaserOdometry2DNode::resetClockHistory(double stamp)
{
  RCLCPP_WARN(get_logger(), "Clock jumped backwards by more than 1 s; resetting scan and odometry history");
  retired_epoch_end = std::max({retired_epoch_end, newest_scan_stamp * 1e-9,
      odom_prior_buf.empty() ? -1.0 : odom_prior_buf.back().t});
  reset_stamp = stamp;
  reset_clock_time = get_clock()->now();
  odom_prior_buf.clear();
  buffer_->clear();
  pending_scans.clear();
  newest_scan_stamp = -1;
  references.clear();
  still_since = -1.0;
  have_matched_prior = false;
  odom_restarted = false;
  has_odom_prior = false;
  odom_prior_increment = Pose3d::Identity();
  rf2o_ref.first_laser_scan = true;
  rf2o_ref.module_initialized = false;
  last_scan_stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
  last_failed_scan_stamp = last_scan_stamp;
  failed_extra = recovery_step = min_scan_gap = 0.0;
}


// The executor must remain free to receive odometry and TF while we wait.
void CLaserOdometry2DNode::drainPendingScans()
{
  while (GT_pose_initialized && !pending_scans.empty())
  {
    const auto scan = pending_scans.front();
    const double stamp = rclcpp::Time(scan->header.stamp).seconds();
    // Scans from before a new odometry origin run without a prior. Across a
    // longer gap that match could settle metres off, so resume from the held pose.
    const bool before_origin = odom_restarted && stamp < odom_prior_buf.front().t;
    if (odom_restarted && stamp - rf2o_ref.last_odom_time.seconds() > 0.5)
    {
      rf2o_ref.first_laser_scan = true;
      rf2o_ref.module_initialized = false;
    }
    if (rf2o_ref.is_initialized() && !rf2o_ref.acceptsScanGeometry(*scan))
    {
      pending_scans.pop_front();
      continue;
    }
    // Nothing matches a blank reference, and a failed match would restore it.
    if (!rf2o_ref.is_initialized() && std::none_of(scan->ranges.begin(), scan->ranges.end(),
        [](float r) {return std::isfinite(r) && r > 0.f;}))
    {
      RF2O_WARN(warnings, get_logger(), "blank_first_scan",
          "Waiting for a scan with returns before initializing");
      pending_scans.pop_front();
      continue;
    }
    // Once initialized, waiting ends after 1 s of newer scans, so a stalled
    // /odom or TF stream degrades as before instead of stopping rf2o.
    // Sim startup stalls both for ~0.6 s; giving up sooner seeds the next
    // match with a bad constant-velocity guess.
    const bool overdue = rf2o_ref.is_initialized() &&
        (rclcpp::Time(pending_scans.back()->header.stamp) -
         rclcpp::Time(scan->header.stamp)).seconds() > 1.0;
    OdomSample prior{};
    const bool have_prior = !odom_prior_topic.empty() && odomPriorAt(stamp, prior);
    if (!odom_prior_topic.empty() && !have_prior && !before_origin)
    {
      if (!odom_prior_buf.empty() && stamp < odom_prior_buf.front().t)
      {
        pending_scans.pop_front();
        continue;  // History cannot grow backwards to cover this scan.
      }
      if (!overdue)
        return;
    }
    // No timeout here: callbacks must run to supply the missing transform.
    if (!overdue && !buffer_->canTransform(base_frame_id, scan->header.frame_id,
                                           tf2_ros::fromMsg(scan->header.stamp) +
                                           std::chrono::nanoseconds(static_cast<int64_t>(
                                               extrinsic_lookahead_s * 1e9))))
      return;
    last_scan = *scan;
    if (!setLaserPoseFromTf(overdue) && !overdue)
      return;
    pending_scans.pop_front();
    rf2o_ref.current_scan_time = scan->header.stamp;  // Also stamps a skipped scan's grade.
    // A stale extrinsic hides how far a panning head turned, and matching or
    // seeding across that swing reads it as translation. Skip the scan like a
    // dropped one: the next fresh scan matches across the gap.
    if (extrinsic_stale && confidence_enabled)
    {
      last_scan_stamp = rf2o_ref.last_odom_time;
      publishQuality(Tier::FAILED, "extrinsic_stale", MatchQuality(),
                     Eigen::Vector2d::Zero(), "none");
      continue;
    }
    if (rf2o_ref.first_laser_scan)
    {
      auto pose = initial_robot_pose.pose.pose;
      // Topic origins seed only the first initialization; rewinds keep odom continuous.
      if (pose_initialized_once)
      {
        pose.position.x = rf2o_ref.robot_pose_.translation().x();
        pose.position.y = rf2o_ref.robot_pose_.translation().y();
        tf2::Quaternion yaw;
        yaw.setRPY(0.0, 0.0, rf2o::getYaw(rf2o_ref.robot_pose_.rotation()));
        pose.orientation = tf2::toMsg(yaw);
      }
      else if (initPose_sub && odom_prior_sub &&
          std::string(initPose_sub->get_topic_name()) == odom_prior_sub->get_topic_name())
      {
        pose.position.x = prior.x;
        pose.position.y = prior.y;
        tf2::Quaternion yaw;
        yaw.setRPY(0.0, 0.0, prior.yaw);
        pose.orientation = tf2::toMsg(yaw);
      }
      rf2o_ref.init(last_scan, pose);
      rf2o_ref.first_laser_scan = false;
      pose_initialized_once = true;
      last_scan_stamp = scan->header.stamp;
      RCLCPP_INFO(get_logger(), "Initialized at scan %.9f: x=%.6f y=%.6f",
                  stamp, pose.position.x, pose.position.y);
    }
    else
    {
      warnOnSkippedScan();
      process();
    }
    if (rf2o_ref.last_odom_time == rclcpp::Time(scan->header.stamp))
    {
      matched_prior = prior;
      have_matched_prior = have_prior;
      odom_restarted = odom_restarted && !have_prior;
    }
  }
}


/**
 * Sets rf2o's laser->base_frame_id extrinsic from TF at the scan's stamp.
 * With allow_latest, falls back to the latest transform, stale if more than
 * max_extrinsic_age from the scan. Returns false, keeping the last
 * known-good transform, if no lookup succeeds.
 */
bool CLaserOdometry2DNode::setLaserPoseFromTf(bool allow_latest)
{
  geometry_msgs::msg::TransformStamped tf_laser;

  extrinsic_stale = true;
  extrinsic_age = -1.0;
  try
  {
    tf_laser = buffer_->lookupTransform(base_frame_id, last_scan.header.frame_id,
                                        tf2_ros::fromMsg(last_scan.header.stamp));
    extrinsic_stale = false;
    extrinsic_age = 0.0;
  }
  catch (tf2::TransformException &)
  {
    if (!allow_latest)
      return false;
    try
    {
      tf_laser = buffer_->lookupTransform(base_frame_id, last_scan.header.frame_id,
                                          tf2::TimePointZero);
      extrinsic_age = std::abs((rclcpp::Time(last_scan.header.stamp) -
                                rclcpp::Time(tf_laser.header.stamp)).seconds());
      extrinsic_stale = extrinsic_age > max_extrinsic_age;
    }
    catch (tf2::TransformException &ex)
    {
      RF2O_WARN(warnings, get_logger(), "tf_lookup",
          "Could not look up %s -> %s, keeping last known transform: %s",
          base_frame_id.c_str(), last_scan.header.frame_id.c_str(), ex.what());
      return false;
    }
  }

  // Keep this transform as Eigen Matrix3d
  tf2::Transform transform;
  tf2::convert(tf_laser.transform, transform);
  const tf2::Matrix3x3 &basis = transform.getBasis();
  Eigen::Matrix3d R;

  for(int r = 0; r < 3; r++)
    for(int c = 0; c < 3; c++)
      R(r,c) = basis[r][c];

  Pose3d laser_tf(R);

  const tf2::Vector3 &t = transform.getOrigin();
  laser_tf.translation()(0) = t[0];
  laser_tf.translation()(1) = t[1];
  laser_tf.translation()(2) = t[2];

  // Sets this transform in rf2o
  rf2o_ref.setLaserPose(laser_tf);

  return true;
}


/**
 * Warns when the gap to the previous scan's stamp exceeds 1.5 scan periods,
 * i.e. a scan was lost upstream or dropped from the full subscription queue.
 * The period is the scan's scan_time, or the smallest gap seen if that is 0.
*/
void CLaserOdometry2DNode::warnOnSkippedScan()
{
  const rclcpp::Time stamp(last_scan.header.stamp);
  if (last_scan_stamp.nanoseconds() > 0)
  {
    const double gap = (stamp - last_scan_stamp).seconds();
    if (gap > 0.0 && (min_scan_gap <= 0.0 || gap < min_scan_gap))
      min_scan_gap = gap;
    const double period = last_scan.scan_time > 0.0f ? last_scan.scan_time : min_scan_gap;
    last_gap_periods = period > 0.0 ? gap / period : 0.0;
    if (period > 0.0 && gap > 1.5 * period)
      RF2O_WARN(warnings, get_logger(), "scan_gap", "Scan gap %.3fs is %.1f scan periods; a scan was skipped",
                  gap, gap / period);
  }
  last_scan_stamp = stamp;
}


/**
 * Estimate the odometry from last_scan against the previous scan, grade the
 * match, and publish it. With confidence_enabled, a failed match advances
 * the pose by wheel odometry's increment instead (or publishes nothing if
 * there is none) and every match's covariance follows its tier.
*/
void CLaserOdometry2DNode::process()
{
  if (!rf2o_ref.is_initialized())
    return;

  // Replace the constant-velocity guess with measured motion, if any.
  const MatrixS31 previous_prior = rf2o_ref.kai_loc_old_;
  const IncrementCov previous_covariance = rf2o_ref.cov_odo;
  has_odom_prior = !odom_prior_topic.empty() && setOdomPrior();
  const Reference *ref = reference_scans && parked() ? findReference() : nullptr;
  if (ref && !seedFromReference(*ref))
    ref = nullptr;

  const bool solved = rf2o_ref.odometryCalculation(last_scan, ref ? &ref->scan : nullptr);
  const MatchQuality &q = rf2o_ref.getMatchQuality();

  // Per-axis std-dev and axes of the match's x/y covariance, laser frame.
  Eigen::Matrix2d cov_xy = q.cov.topLeftCorner<2, 2>().cast<double>();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov_xy);
  const Eigen::Vector2d sigma = eig.eigenvalues().cwiseMax(0.0).cwiseSqrt();

  std::string reason;
  const Tier tier = classify(solved, q, sigma, reason);
  const char *increment = solved ? "scan" : "none";

  if (tier == Tier::FAILED && confidence_enabled)
  {
    const double dt = (rf2o_ref.current_scan_time -
        std::max(rf2o_ref.last_odom_time, last_failed_scan_stamp)).seconds();
    last_failed_scan_stamp = rf2o_ref.current_scan_time;
    failed_extra = std::min(max_failed_variance, failed_extra + failed_variance_rate * std::max(dt, 0.0));
    recovery_step = failed_extra / std::max(recovery_matches, 1);
    if (has_odom_prior)
    {
      // Discard the match (IMPLAUSIBLE_SPEED left the pose untouched too)
      // and carry the pose on wheel odometry across this scan.
      if (rf2o_ref.deadReckon(odom_prior_increment))
        increment = "odom";
    }
  }
  else if (tier != Tier::FAILED)
  {
    failed_extra = std::max(0.0, failed_extra - recovery_step);
  }

  if (std::strcmp(increment, "none") == 0)
  {
    if (reference_scans && tier == Tier::FAILED)
      references.clear();
    // Keep the pyramid, pose, head reference and wheel reference coherent.
    // The next attempt spans the entire unaccepted interval.
    rf2o_ref.discardScan();
    rf2o_ref.kai_loc_old_ = previous_prior;
    rf2o_ref.cov_odo = previous_covariance;
    last_scan_stamp = rf2o_ref.last_odom_time;
    RF2O_WARN(warnings, get_logger(), "failed_match",
      "Scan match failed (%s), not publishing", reason.c_str());
    publishQuality(tier, reason, q, sigma, increment);
    return;
  }

  if (reference_scans)
    updateReferences(tier, ref);

  // Position covariance in odom_frame_id: the floor, plus the tier's
  // inflation along each weak axis of the match, rotated out of the laser
  // frame through the previous laser pose.
  Eigen::Matrix2d cov = Eigen::Matrix2d::Identity() * position_covariance;
  if (confidence_enabled)
  {
    Eigen::Matrix2d extra_laser = Eigen::Matrix2d::Zero();
    if (tier == Tier::DEGRADED)
    {
      const bool few_points = q.points > 0 &&
          double(q.valid_points) / q.points < min_valid_fraction;
      for (int i = 0; i < 2; i++)
      {
        if (few_points || !q.finest_level_solved ||
            sigma(i) > max_match_sigma || last_gap_periods > 1.5)
          extra_laser += degraded_position_variance *
              eig.eigenvectors().col(i) * eig.eigenvectors().col(i).transpose();
      }
    }
    const Eigen::Matrix2d R = rf2o_ref.laser_oldpose_.rotation().topLeftCorner<2, 2>();
    cov += R * extra_laser * R.transpose();
    cov += Eigen::Matrix2d::Identity() * failed_extra;
  }

  publishQuality(tier, reason, q, sigma, increment);
  publish(cov);
}


/** Per-axis std-dev of a match's x/y covariance, laser frame. */
Eigen::Vector2d CLaserOdometry2DNode::matchSigma(const MatchQuality &q)
{
  const Eigen::Matrix2d cov = q.cov.topLeftCorner<2, 2>().cast<double>();
  return Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(cov).eigenvalues().cwiseMax(0.0).cwiseSqrt();
}


/**
 * Grade a match from the matcher's own evidence; /odom is never compared
 * against, so wheel slip can't lower confidence. reason names every
 * threshold crossed.
 */
CLaserOdometry2DNode::Tier CLaserOdometry2DNode::classify(
    bool solved, const MatchQuality &q, const Eigen::Vector2d &sigma, std::string &reason) const
{
  const double valid_fraction = q.points > 0 ? double(q.valid_points) / q.points : 0.0;
  if (!solved)
  {
    reason = failureName(q.failure);
    return Tier::FAILED;
  }
  if (valid_fraction < fail_valid_fraction)
  {
    reason = "few_points";  // only reachable with confidence off
    return Tier::FAILED;
  }
  if (max_speed > 0.0 && q.speed > std::max(max_speed, max_good_speed))
  {
    reason = "implausible_speed";  // likewise
    return Tier::FAILED;
  }

  std::vector<std::string> why;
  if (valid_fraction < min_valid_fraction) why.push_back("valid_fraction");
  if (!q.finest_level_solved) why.push_back("finest_level");
  if (sigma.maxCoeff() > max_match_sigma) why.push_back("sigma");
  if (last_gap_periods > 1.5) why.push_back("scan_gap");
  if (extrinsic_stale) why.push_back("extrinsic_stale");
  reason.clear();
  for (const auto &w : why)
    reason += (reason.empty() ? "" : ",") + w;
  if (!why.empty() && max_speed > 0.0 && q.speed > max_speed)
  {
    reason = "implausible_speed," + reason;
    return Tier::FAILED;
  }
  return why.empty() ? Tier::GOOD : Tier::DEGRADED;
}


/**
 * One DiagnosticArray per scan on <odom_topic>/quality, stamped with the
 * scan's stamp: the tier as the status level, the signals as values.
 */
void CLaserOdometry2DNode::publishQuality(Tier tier, const std::string &reason,
    const MatchQuality &q, const Eigen::Vector2d &sigma, const char *increment)
{
  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = rf2o_ref.current_scan_time;
  arr.header.frame_id = base_frame_id;
  diagnostic_msgs::msg::DiagnosticStatus st;
  st.name = std::string(get_name()) + ": scan match";
  static const char *names[] = {"good", "degraded", "failed"};
  st.level = tier == Tier::GOOD ? st.OK : tier == Tier::DEGRADED ? st.WARN : st.ERROR;
  st.message = names[int(tier)];
  if (!reason.empty())
    st.message += " (" + reason + ")";
  auto kv = [&st](const std::string &k, const std::string &v) {
    diagnostic_msgs::msg::KeyValue p; p.key = k; p.value = v; st.values.push_back(p);
  };
  for (const auto & entry : warnings.events)
    kv("warning_total: " + entry.first, std::to_string(entry.second.count));
  for (const auto & entry : rf2o_ref.warnings.events)
    kv("matcher_warning_total: " + entry.first, std::to_string(entry.second.count));
  kv("tier", names[int(tier)]);
  kv("applied", confidence_enabled ? "true" : "false");
  kv("increment", increment);
  kv("valid_fraction", std::to_string(q.points > 0 ? double(q.valid_points) / q.points : 0.0));
  kv("levels_solved", std::to_string(q.levels_solved));
  kv("finest_level_solved", q.finest_level_solved ? "true" : "false");
  kv("sigma_max_m", std::to_string(sigma.maxCoeff()));
  kv("sigma_min_m", std::to_string(sigma.minCoeff()));
  kv("speed_mps", std::to_string(q.speed));
  kv("scan_gap_periods", std::to_string(last_gap_periods));
  kv("extrinsic_stale", extrinsic_stale ? "true" : "false");
  kv("extrinsic_age_s", std::to_string(extrinsic_age));
  kv("failed_extra_m2", std::to_string(failed_extra));
  arr.status.push_back(st);
  quality_pub->publish(arr);
}


void CLaserOdometry2DNode::odomPriorCallBack(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  OdomSample s;
  s.t = rclcpp::Time(msg->header.stamp).seconds();
  s.x = msg->pose.pose.position.x;
  s.y = msg->pose.pose.position.y;
  s.yaw = tf2::getYaw(msg->pose.pose.orientation);
  s.speed = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
  if (!std::isfinite(s.t) || !std::isfinite(s.x) ||
      !std::isfinite(s.y) || !std::isfinite(s.yaw))
    return;
  if (!std::isfinite(s.speed)) s.speed = 0.0;
  if (retiredClockStamp(s.t))
    return;
  if (!odom_prior_buf.empty())
  {
    if (odom_prior_buf.back().t - s.t > 1.0)
      resetClockHistory(s.t);
  }
  if (!odom_prior_buf.empty())
  {
    if (s.t == odom_prior_buf.back().t)
      return;  // duplicate stamp
    if (s.t < odom_prior_buf.back().t)
      return;  // Reject reordered data without changing the reference history.
    if (reject_odom_steps && odomStepped(odom_prior_buf.back(), s))
    {
      RF2O_WARN(warnings, get_logger(), "odom_step", "%s stepped %.2f m in %.3f s, not motion; "
        "continuing from the new origin", odom_prior_topic.c_str(),
        std::hypot(s.x - odom_prior_buf.back().x, s.y - odom_prior_buf.back().y),
        s.t - odom_prior_buf.back().t);
      odom_prior_buf.clear();
      references.clear();
      still_since = -1.0;
      have_matched_prior = false;
      odom_restarted = true;
    }
  }
  odom_prior_buf.push_back(s);
  while (odom_prior_buf.size() > 2 && odom_prior_buf.back().t - odom_prior_buf.front().t > 2.0)
    odom_prior_buf.pop_front();
  drainPendingScans();
}


/**
 * Whether going from a to b is a new odometry origin, not motion: a restart at
 * zero after a silence, or more than the reported speed and the tyres' grip
 * can cover. See README.md.
 */
bool CLaserOdometry2DNode::odomStepped(const OdomSample &a, const OdomSample &b)
{
  constexpr double max_hold = 0.5;    // s the MCB may send one position as live
  constexpr double max_accel = 8.83;  // m/s^2, sentry COF_WHEEL 0.9 g
  const double step = std::hypot(b.x - a.x, b.y - a.y);
  if (b.t - a.t >= max_hold && std::hypot(b.x, b.y) < 0.05)
    return step > 0.1;
  const double span = b.t - a.t + max_hold;
  return step > std::max(a.speed, b.speed) * span + max_accel * span * span / 4.0;
}


/**
 * Odom pose at time t, linearly interpolated only within covered history.
 */
bool CLaserOdometry2DNode::odomPriorAt(double t, OdomSample &out) const
{
  if (odom_prior_buf.empty() || t < odom_prior_buf.front().t ||
      t > odom_prior_buf.back().t)
    return false;
  if (t <= odom_prior_buf.front().t) { out = odom_prior_buf.front(); return true; }
  if (t >= odom_prior_buf.back().t) { out = odom_prior_buf.back(); return true; }
  for (size_t i = 1; i < odom_prior_buf.size(); i++)
  {
    const OdomSample &a = odom_prior_buf[i - 1], &b = odom_prior_buf[i];
    if (t <= b.t)
    {
      const double k = (b.t > a.t) ? (t - a.t) / (b.t - a.t) : 0.0;
      out.t = t;
      out.x = a.x + k * (b.x - a.x);
      out.y = a.y + k * (b.y - a.y);
      out.yaw = a.yaw + k * std::remainder(b.yaw - a.yaw, 2.0 * M_PI);
      return std::isfinite(out.x) && std::isfinite(out.y) && std::isfinite(out.yaw);
    }
  }
  return false;
}


/**
 * Set rf2o's velocity prior to the odom motion between the last matched
 * scan and this one, as a per-scan increment in the previous laser frame,
 * including the head's swing between the two scans' extrinsics.
 * Leaves the constant-velocity prior in place if odom doesn't cover both.
 */
bool CLaserOdometry2DNode::setOdomPrior()
{
  OdomSample p0 = matched_prior, p1;
  if ((!have_matched_prior && !odomPriorAt(rf2o_ref.last_odom_time.seconds(), p0)) ||
      !odomPriorAt(rf2o_ref.current_scan_time.seconds(), p1))
  {
    RF2O_WARN(warnings, get_logger(), "missing_prior",
      "No %s pose at both scan stamps (%.3f, %.3f; buffer %zu, %.3f..%.3f); "
      "using the constant-velocity prior", odom_prior_topic.c_str(),
      rf2o_ref.last_odom_time.seconds(), rf2o_ref.current_scan_time.seconds(),
      odom_prior_buf.size(), odom_prior_buf.empty() ? 0.0 : odom_prior_buf.front().t,
      odom_prior_buf.empty() ? 0.0 : odom_prior_buf.back().t);
    return false;
  }
  RCLCPP_INFO_ONCE(get_logger(), "Seeding scan matches from %s", odom_prior_topic.c_str());

  // Robot increment in the previous robot frame, then into the laser frame.
  const double c = std::cos(p0.yaw), s = std::sin(p0.yaw);
  const double dx = p1.x - p0.x, dy = p1.y - p0.y;
  Pose3d robot_inc = Pose3d::Identity();
  robot_inc.linear() = rf2o::matrixYaw(std::remainder(p1.yaw - p0.yaw, 2.0 * M_PI));
  robot_inc.translation() << c * dx + s * dy, -s * dx + c * dy, 0.0;
  const Pose3d laser_inc = rf2o_ref.laserIncrement(robot_inc);

  MatrixS31 prior;
  prior << laser_inc.translation()(0), laser_inc.translation()(1),
      rf2o::getYaw(laser_inc.rotation());
  if (!robot_inc.matrix().allFinite() || !laser_inc.matrix().allFinite() || !prior.allFinite())
    return false;
  odom_prior_increment = robot_inc;
  rf2o_ref.kai_loc_old_ = prior;
  return true;
}


/**
 * Whether odom has stayed within reference_still_distance for
 * reference_still_time. Odom moving, or missing, drops every reference, so
 * a driving robot matches scan to scan. Odom only picks what to match
 * against; the match still measures a shove with the wheels held.
 */
bool CLaserOdometry2DNode::parked()
{
  const double t = rf2o_ref.current_scan_time.seconds();
  OdomSample odom;
  if (!has_odom_prior || !odomPriorAt(t, odom))
  {
    still_since = -1.0;
    references.clear();
    return false;
  }
  if (still_since < 0.0 || t < still_since ||
      std::hypot(odom.x - still_odom.x, odom.y - still_odom.y) > reference_still_distance)
  {
    still_odom = odom;
    still_since = t;
    references.clear();
  }
  return t - still_since >= reference_still_time;
}


/**
 * One anchor per park; the matcher prewarps the stamped head offset before
 * solving residual robot motion. No independent head-angle chains exist.
 */
const CLaserOdometry2DNode::Reference *CLaserOdometry2DNode::findReference() const
{
  if (references.empty() || rf2o_ref.current_scan_time.seconds() -
      references.front().scan.stamp.seconds() >= reference_max_age)
    return nullptr;
  return &references.front();
}


/**
 * Seed the match with odom's motion since the reference, through the
 * extrinsics at both stamps, as setOdomPrior() does for the previous scan.
 */
bool CLaserOdometry2DNode::seedFromReference(const Reference &ref)
{
  OdomSample p1;
  if (!has_odom_prior || !odomPriorAt(rf2o_ref.current_scan_time.seconds(), p1))
    return false;
  const OdomSample &p0 = ref.odom;
  const double c = std::cos(p0.yaw), s = std::sin(p0.yaw);
  const double dx = p1.x - p0.x, dy = p1.y - p0.y;
  Pose3d robot_inc = Pose3d::Identity();
  robot_inc.linear() = rf2o::matrixYaw(std::remainder(p1.yaw - p0.yaw, 2.0 * M_PI));
  robot_inc.translation() << c * dx + s * dy, -s * dx + c * dy, 0.0;
  const Pose3d laser_inc =
      ref.scan.laser_pose_on_robot.inverse() * robot_inc * rf2o_ref.laser_pose_on_robot_;
  MatrixS31 prior;
  prior << laser_inc.translation()(0), laser_inc.translation()(1),
      rf2o::getYaw(laser_inc.rotation());
  if (!robot_inc.matrix().allFinite() || !laser_inc.matrix().allFinite() || !prior.allFinite())
    return false;
  rf2o_ref.kai_loc_old_ = prior;
  return true;
}


/**
 * Drop weak, moved or expired anchors. Refresh from a good anchored scan
 * before expiry, so a new anchor inherits the current accepted frame.
 */
void CLaserOdometry2DNode::updateReferences(Tier tier, const Reference *used)
{
  if (tier != Tier::GOOD)
  {
    references.clear();
    return;
  }
  const Eigen::Vector2d xy = rf2o_ref.robot_pose_.translation().head<2>();
  const double t = rf2o_ref.current_scan_time.seconds();
  // Refresh while still anchored; an interruption past the deadline cannot
  // use an expired scan to publish one last biased pose.
  const bool refresh = extrinsic_age == 0.0 && used &&
      t - used->scan.stamp.seconds() >= 0.9 * reference_max_age;
  references.erase(std::remove_if(references.begin(), references.end(),
      [&](const Reference &r) {
        return (refresh && &r == used) || t - r.scan.stamp.seconds() >= reference_max_age ||
            (r.robot_xy - xy).norm() > reference_max_offset;
      }),
      references.end());
  OdomSample odom;
  if (extrinsic_age == 0.0 && references.empty() && parked() &&
      odomPriorAt(rf2o_ref.current_scan_time.seconds(), odom))
  {
    references.push_back(Reference{rf2o_ref.currentReference(), odom, xy});
  }
}


/**
 * This function is used to initialize the robot pose before estimating its odometry.
 * By default the odometry will start from pose_0, but when comparing different methods
 * it may be necessary to start from a different pose.
*/
void CLaserOdometry2DNode::initPoseCallBack(const nav_msgs::msg::Odometry::SharedPtr new_initPose)
{
  // Initialize module on first GT pose. Else do Nothing!
  if (!GT_pose_initialized)
  {
    const auto &pose = new_initPose->pose.pose;
    tf2::Quaternion q;
    tf2::fromMsg(pose.orientation, q);
    const double norm = q.length2();
    if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
        !std::isfinite(pose.position.z) || !std::isfinite(norm) || norm <= 0.0)
      return;
    initial_robot_pose = *new_initPose;
    initial_robot_pose.pose.pose.orientation = tf2::toMsg(q.normalized());
    GT_pose_initialized = true;
    drainPendingScans();
  }
}


/**
 * Publish current odocmetry estimation over ROS
 * According to the node parameters it will publish over tf and/or especified topic
*/
void CLaserOdometry2DNode::publish(const Eigen::Matrix2d &position_cov)
{
  // 1. publish odom as a topic (no harm!)
  RCLCPP_DEBUG(get_logger(), "Publishing odom over topic:[%s]", odom_topic.c_str());
  tf2::Quaternion tf_quaternion;
  tf_quaternion.setRPY(0.0, 0.0, rf2o::getYaw(rf2o_ref.published_robot_pose_.rotation()));
  geometry_msgs::msg::Quaternion quaternion = tf2::toMsg(tf_quaternion);
  
  // compose odom msg
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = rf2o_ref.last_odom_time;    // the time of the last scan used!
  odom.header.frame_id = odom_frame_id;
  //set the position
  odom.pose.pose.position.x = rf2o_ref.published_robot_pose_.translation()(0);
  odom.pose.pose.position.y = rf2o_ref.published_robot_pose_.translation()(1);
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = quaternion;
  //set the velocity
  odom.child_frame_id = base_frame_id;
  odom.twist.twist.linear.x = rf2o_ref.lin_speed;    //linear speed
  odom.twist.twist.linear.y = rf2o_ref.lat_speed;
  odom.twist.twist.angular.z = rf2o_ref.ang_speed;   //angular speed

  // Report real measurement uncertainty. Both covariance matrices are 6x6
  // row-major over (x, y, z, roll, pitch, yaw), so the variance for each
  // axis sits on the diagonal at index 7*i.
  //
  // Leaving these all-zero (the default-constructed state, and what this
  // node did previously) is not neutral: a variance of exactly zero reads
  // as "infinitely certain" to a Kalman filter, so a consumer such as
  // robot_localization's ekf_node has no basis on which to weigh this
  // estimate against any other source.
  //
  // This is a planar scan matcher, so only x/y/yaw are actually observed.
  // The unobserved z/roll/pitch axes get a large variance rather than zero
  // so that a consumer configured to fuse them treats them as
  // uninformative instead of perfectly known.
  const double UNOBSERVED = 1e6;
  odom.pose.covariance[0]  = position_cov(0, 0);    // x
  odom.pose.covariance[1]  = position_cov(0, 1);
  odom.pose.covariance[6]  = position_cov(1, 0);
  odom.pose.covariance[7]  = position_cov(1, 1);    // y
  odom.pose.covariance[14] = UNOBSERVED;            // z
  odom.pose.covariance[21] = UNOBSERVED;            // roll
  odom.pose.covariance[28] = UNOBSERVED;            // pitch
  odom.pose.covariance[35] = yaw_covariance;        // yaw

  odom.twist.covariance[0]  = linear_velocity_covariance;   // vx
  odom.twist.covariance[7]  = linear_velocity_covariance;   // vy
  odom.twist.covariance[14] = UNOBSERVED;                   // vz
  odom.twist.covariance[21] = UNOBSERVED;                   // vroll
  odom.twist.covariance[28] = UNOBSERVED;                   // vpitch
  odom.twist.covariance[35] = angular_velocity_covariance;  // vyaw

  //publish the message
  odom_pub->publish(odom);

  // 2. publish over tf? (one one node should publish this transform!)
  if (publish_tf)
  {
    RCLCPP_DEBUG(get_logger(), "Publishing TF: [base_link] to [odom]");
    geometry_msgs::msg::TransformStamped odom_trans;
    odom_trans.header.stamp = rf2o_ref.last_odom_time;    // the time of the last scan used!
    odom_trans.header.frame_id = odom_frame_id;
    odom_trans.child_frame_id = base_frame_id;
    odom_trans.transform.translation.x = rf2o_ref.published_robot_pose_.translation()(0);
    odom_trans.transform.translation.y = rf2o_ref.published_robot_pose_.translation()(1);
    odom_trans.transform.translation.z = 0.0;
    odom_trans.transform.rotation = quaternion;
    //send the transform
    odom_broadcaster->sendTransform(odom_trans);
  }
}




//-----------------------------------------------------------------------------------
//                                   MAIN
//-----------------------------------------------------------------------------------
#ifndef RF2O_NODE_TEST
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // Scan-driven: LaserCallBack does all the work, so there is no loop rate.
  rclcpp::spin(std::make_shared<rf2o::CLaserOdometry2DNode>());
  rclcpp::shutdown();

  return 0;
}

#endif
