#include "startup_fixture.hpp"

namespace
{
using rf2o_test::Startup;

TEST_F(Startup, WaitsForFutureOdomAndTfThenSeedsAtScanStamp)
{
  odom(1.0, 0.0);
  scan(1.5);
  EXPECT_FALSE(node->rf2o_ref.is_initialized());
  odom(2.0, 1.0);
  EXPECT_FALSE(node->rf2o_ref.is_initialized());
  tf();
  node->drainPendingScans();
  ASSERT_TRUE(node->rf2o_ref.is_initialized());
  EXPECT_NEAR(node->rf2o_ref.robot_pose_.translation().x(), 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.5);
  EXPECT_TRUE(node->pending_scans.empty());
}

TEST_F(Startup, ExtrinsicLookaheadWaitsForANewerTfSample)
{
  node->extrinsic_lookahead_s = 0.001;
  odom(1.0, 0.0);
  odom(2.0, 1.0);
  tfAt(1.5);
  scan(1.5);
  EXPECT_FALSE(node->rf2o_ref.is_initialized());
  tfAt(1.51);
  node->drainPendingScans();
  EXPECT_TRUE(node->rf2o_ref.is_initialized());
}

TEST_F(Startup, NoLookaheadUsesTfAtTheStamp)
{
  odom(1.0, 0.0);
  odom(2.0, 1.0);
  tfAt(1.5);
  scan(1.5);
  EXPECT_TRUE(node->rf2o_ref.is_initialized());
}

TEST_F(Startup, NeverHoldsOdomEndpoint)
{
  odom(1.0, 0.0);
  tf();
  scan(1.025);
  EXPECT_FALSE(node->rf2o_ref.is_initialized());
  odom(1.05, 0.2);
  ASSERT_TRUE(node->rf2o_ref.is_initialized());
  EXPECT_NEAR(node->rf2o_ref.robot_pose_.translation().x(), 0.1, 1e-8);
}

TEST_F(Startup, CustomInitKeepsExplicitOrigin)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"init_pose_from_topic", "/custom_origin"},
                               {"odom_prior_topic", "/odom"}});
  node = std::make_unique<rf2o::CLaserOdometry2DNode>(options);
  odom(1.0, 7.0);
  odom(2.0, 8.0);
  tf();
  scan(1.5);
  ASSERT_TRUE(node->rf2o_ref.is_initialized());
  EXPECT_DOUBLE_EQ(node->rf2o_ref.robot_pose_.translation().x(), 7.0);
}

TEST_F(Startup, QueueIsBoundedAndRejectsNonmonotonicScans)
{
  for (int i = 0; i < 200; ++i) scan(1.0 + i * 0.001);
  ASSERT_EQ(node->pending_scans.size(), 100u);
  const auto front = node->pending_scans.front();
  scan(1.199);
  scan(1.15);
  EXPECT_EQ(node->pending_scans.size(), 100u);
  EXPECT_EQ(node->pending_scans.front(), front);
  scan(4.0);
  EXPECT_EQ(node->pending_scans.size(), 1u);
}

TEST_F(Startup, OnlyCentredIncreasingGridsInitialize)
{
  const float pi = static_cast<float>(M_PI), nan = std::numeric_limits<float>::quiet_NaN();
  const float step = 2 * pi / 720;
  struct Grid {const char *name; float min, max, increment; size_t beams; bool supported;};
  for (const Grid &g : std::vector<Grid>{
      {"robot and sim", -pi, pi, 2 * pi / 719, 720, true},
      // As sllidar_node computes it: pi - DEG2RAD(360.0f), in float.
      {"driver rounding", static_cast<float>(M_PI - static_cast<float>(2 * M_PI)), pi,
       2 * pi / 719, 720, true},
      {"full turn, no repeated endpoint", -pi, pi - step, step, 720, true},
      {"half turn ahead", -pi / 2, pi / 2, pi / 180, 181, true},
      {"0 to pi", 0.0f, pi, pi / 180, 181, false},
      {"0 to 2 pi", 0.0f, 2 * pi, 2 * pi / 719, 720, false},
      {"two increments off", -pi, pi - 2 * step, step, 719, false},
      {"decreasing", pi, -pi, -2 * pi / 719, 720, false},
      {"not a number", nan, pi, 2 * pi / 719, 720, false}})
  {
    SCOPED_TRACE(g.name);
    SetUp();
    odom(1.0, 0.0);
    odom(2.0, 0.0);
    tf();
    auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
    msg->header.stamp = rf2o_test::stampAt(1.5);
    msg->header.frame_id = "laser";
    msg->angle_min = g.min;
    msg->angle_max = g.max;
    msg->angle_increment = g.increment;
    msg->ranges.resize(g.beams, 2.0f);
    node->LaserCallBack(msg);
    EXPECT_EQ(node->rf2o_ref.is_initialized(), g.supported);
    EXPECT_EQ(node->warnings.events.count("unsupported_grid"), g.supported ? 0u : 1u);
    if (!g.supported)
    {
      scan(1.6);  // A supported grid still initializes afterwards.
      EXPECT_TRUE(node->rf2o_ref.is_initialized());
      continue;
    }
    // The matcher's points must lie at the advertised bearings.
    const auto &range = node->rf2o_ref.range[0];
    for (size_t i = 0; i < g.beams; ++i)
    {
      const double bearing = g.min + i * static_cast<double>(g.increment);
      ASSERT_NEAR(node->rf2o_ref.xx[0](i), range(i) * std::cos(bearing), 0.01) << i;
      ASSERT_NEAR(node->rf2o_ref.yy[0](i), range(i) * std::sin(bearing), 0.01) << i;
    }
  }
}

TEST_F(Startup, QueuedGeometryChangeCannotAdvanceMatchedReference)
{
  odom(1.0, 0.0);
  scan(1.5);
  scan(1.6);
  node->pending_scans.back()->ranges.resize(360);
  odom(2.0, 1.0);
  tf();
  node->drainPendingScans();
  EXPECT_TRUE(node->pending_scans.empty());
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.5);
  EXPECT_DOUBLE_EQ(node->matched_prior.t, 1.5);
}

TEST_F(Startup, BlankFirstScansDoNotBecomeTheReference)
{
  // The first run has the robot's wheel prior, the second has none to recover with.
  for (const char *prior : {"/odom", ""})
  {
    SCOPED_TRACE(prior);
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"init_pose_from_topic", "/odom"}, {"odom_prior_topic", prior},
                                 {"confidence_enabled", true}});
    node = std::make_unique<rf2o::CLaserOdometry2DNode>(options);
    odom(0.9, 0.0);
    odom(2.0, 0.0);
    tf();
    for (double t : {1.0, 1.1}) blankScan(t);
    EXPECT_FALSE(node->rf2o_ref.is_initialized());
    EXPECT_TRUE(node->pending_scans.empty());
    for (int i = 2; i < 6; ++i) scene(1.0 + i * 0.1, 0.0, 0.0, 0.0, false, false, true);
    ASSERT_TRUE(node->rf2o_ref.is_initialized());
    EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.5);
    EXPECT_EQ(node->rf2o_ref.getMatchQuality().failure, rf2o::MatchQuality::Failure::NONE);
    EXPECT_EQ(node->rf2o_ref.getMatchQuality().levels_solved, 5);
    // A blank sweep mid-stream costs at most the matches that touch it.
    blankScan(1.6);
    for (int i = 7; i < 10; ++i) scene(1.0 + i * 0.1, 0.0, 0.0, 0.0, false, false, true);
    EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.9);
    EXPECT_EQ(node->rf2o_ref.getMatchQuality().failure, rf2o::MatchQuality::Failure::NONE);
    EXPECT_NEAR(node->rf2o_ref.robot_pose_.translation().norm(), 0.0, 0.01);
  }
}

TEST_F(Startup, WheelFallbackSpansQueueDropsAfterHistoryExpires)
{
  node->confidence_enabled = true;
  odom(1.0, 0.0);
  tf();
  scan(1.0);
  odom(2.0, 1.0);
  odom(4.0, 3.0);
  ASSERT_GT(node->odom_prior_buf.front().t, 1.0);
  scan(4.0);  // First match has no usable previous pyramid: wheel fallback.
  EXPECT_TRUE(node->has_odom_prior);
  EXPECT_NEAR(node->rf2o_ref.robot_pose_.translation().x(), 3.0, 1e-6);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 4.0);
}

TEST_F(Startup, StalledOdomStopsBlockingOnceANewerScanQueues)
{
  node->confidence_enabled = true;
  odom(1.0, 0.0);
  tf();
  scan(1.0);
  odom(1.1, 0.1);
  scan(1.1);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_scan_time_.seconds(), 1.1);
  scan(1.2);  // /odom stops: waits for 1 s of newer scans.
  scan(2.2);
  EXPECT_EQ(node->pending_scans.size(), 2u);
  scan(2.3);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_scan_time_.seconds(), 1.2);
  EXPECT_FALSE(node->has_odom_prior);
  EXPECT_TRUE(node->have_matched_prior);
  EXPECT_DOUBLE_EQ(node->matched_prior.t, 1.1);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.1);
  EXPECT_EQ(node->pending_scans.size(), 2u);
}

TEST_F(Startup, ResolvedTopicsSeedAtScanTime)
{
  for (const auto &args : std::vector<std::vector<std::string>>{
      {}, {"--ros-args", "-r", "__ns:=/robot"},
      {"--ros-args", "-r", "origin:=/wheel", "-r", "/odom:=/wheel"}})
  {
    rclcpp::NodeOptions options;
    options.arguments(args);
    options.parameter_overrides({{"init_pose_from_topic", args.size() > 4 ? "origin" : "odom"},
                                 {"odom_prior_topic", args.size() == 3 ? "/robot/odom" : "/odom"}});
    node = std::make_unique<rf2o::CLaserOdometry2DNode>(options);
    EXPECT_STREQ(node->initPose_sub->get_topic_name(), node->odom_prior_sub->get_topic_name());
    odom(1.0, 7.0);
    odom(2.0, 8.0);
    tf();
    scan(1.5);
    ASSERT_TRUE(node->rf2o_ref.is_initialized());
    EXPECT_NEAR(node->rf2o_ref.robot_pose_.translation().x(), 7.5, 1e-9);
  }
}

TEST_F(Startup, MovingHeadTimeoutFailureRetainsReferenceAndRecoversFullDisplacement)
{
  node->confidence_enabled = true;
  node->rf2o_ref.fixed_heading = true;
  odom(1.0, 0.0);
  tfAt(1.0, 0.2);
  tfAt(2.5, 0.8);
  scan(1.0);
  const auto pyramid = node->rf2o_ref.range;
  const auto pose = node->rf2o_ref.laser_pose_;
  const auto head = node->rf2o_ref.laser_pose_on_robot_prev_;
  scan(1.1);
  // Force NO_LEVELS while the base/head move and odometry is stalled.
  node->pending_scans.back()->ranges.assign(720, std::numeric_limits<float>::infinity());
  scan(1.2);
  node->pending_scans.back()->ranges.assign(720, std::numeric_limits<float>::infinity());
  scan(2.2);
  EXPECT_FALSE(node->has_odom_prior);
  EXPECT_EQ(node->rf2o_ref.getMatchQuality().failure, rf2o::MatchQuality::Failure::NO_LEVELS);
  EXPECT_TRUE(node->have_matched_prior);
  EXPECT_DOUBLE_EQ(node->matched_prior.t, 1.0);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.0);
  EXPECT_TRUE(node->rf2o_ref.laser_pose_.isApprox(pose));
  EXPECT_TRUE(node->rf2o_ref.laser_pose_on_robot_prev_.isApprox(head));
  for (size_t i = 0; i < pyramid.size(); ++i)
    EXPECT_TRUE(node->rf2o_ref.range[i].isApprox(pyramid[i], 0.0f));
  scan(2.3);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.0);
  EXPECT_DOUBLE_EQ(node->matched_prior.t, 1.0);
  EXPECT_NEAR(node->failed_extra, 0.2 * node->failed_variance_rate, 1e-9);
  // Another failure must retain the same reference, including after history expires.
  node->pending_scans.front()->ranges.assign(720, std::numeric_limits<float>::infinity());
  scan(2.5);
  node->pending_scans.back()->ranges.assign(720, std::numeric_limits<float>::infinity());
  odom(2.5, 0.3);
  EXPECT_TRUE(node->pending_scans.empty());
  EXPECT_NEAR(node->rf2o_ref.robot_pose_.translation().x(), 0.3, 1e-6);
  EXPECT_NEAR(node->rf2o_ref.robot_pose_.translation().y(), 0.0, 1e-6);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 2.5);
  EXPECT_TRUE(node->rf2o_ref.laser_pose_on_robot_prev_.isApprox(node->rf2o_ref.laser_pose_on_robot_));
}

TEST_F(Startup, StalledTfSkipsOverdueScanAsStale)
{
  node->confidence_enabled = true;
  node->max_extrinsic_age = 0.05;
  odom(1.0, 0.0);
  odom(2.0, 0.0);
  tfAt(1.0);
  scan(1.0);
  ASSERT_TRUE(node->rf2o_ref.is_initialized());
  const auto pose = node->rf2o_ref.robot_pose_;
  collectQuality();
  scan(1.1);
  scan(2.0);
  EXPECT_EQ(node->pending_scans.size(), 2u);
  scan(2.2);  // 1.1 is overdue and its latest extrinsic is 0.1 s old.
  EXPECT_TRUE(node->extrinsic_stale);
  const auto grades = takeQuality(1);
  ASSERT_EQ(grades.size(), 1u);
  EXPECT_EQ(grades[0].status.at(0).message, "failed (extrinsic_stale)");
  EXPECT_EQ(rclcpp::Time(grades[0].header.stamp).nanoseconds(), 1100000000);
  EXPECT_TRUE(node->rf2o_ref.robot_pose_.isApprox(pose));
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.0);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_scan_time_.seconds(), 1.0);
  EXPECT_DOUBLE_EQ(node->matched_prior.t, 1.0);
  EXPECT_EQ(node->pending_scans.size(), 2u);
  odom(2.5, 0.0);
  tfAt(2.0);
  tfAt(2.2);
  node->drainPendingScans();
  EXPECT_FALSE(node->extrinsic_stale);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_scan_time_.seconds(), 2.2);
  EXPECT_TRUE(node->pending_scans.empty());
}

TEST_F(Startup, ConsecutiveStaleSkipsAreGradedAtTheirOwnStamps)
{
  node->confidence_enabled = true;
  node->max_extrinsic_age = 0.05;
  odom(1.0, 0.0);
  odom(2.0, 0.0);
  tfAt(1.0);
  scan(1.0);
  ASSERT_TRUE(node->rf2o_ref.is_initialized());
  collectQuality();
  scan(1.1);
  scan(1.2);
  scan(2.3);  // Makes both overdue at once.
  const auto grades = takeQuality(2);
  ASSERT_EQ(grades.size(), 2u);
  EXPECT_EQ(rclcpp::Time(grades[0].header.stamp).nanoseconds(), 1100000000);
  EXPECT_EQ(rclcpp::Time(grades[1].header.stamp).nanoseconds(), 1200000000);
  EXPECT_DOUBLE_EQ(node->rf2o_ref.last_odom_time.seconds(), 1.0);
  EXPECT_DOUBLE_EQ(node->matched_prior.t, 1.0);
}

TEST_F(Startup, RejectsMalformedCustomInitUntilValidPoseArrives)
{
  auto msg = std::make_shared<nav_msgs::msg::Odometry>();
  msg->pose.pose.orientation.w = 1.0;
  msg->pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  node->initPoseCallBack(msg);
  EXPECT_FALSE(node->GT_pose_initialized);
  msg->pose.pose.position.x = 1.0;
  msg->pose.pose.orientation.w = 0.0;
  node->initPoseCallBack(msg);
  EXPECT_FALSE(node->GT_pose_initialized);
  msg->pose.pose.orientation.w = 1.0;
  node->initPoseCallBack(msg);
  EXPECT_TRUE(node->GT_pose_initialized);
}

TEST_F(Startup, NonzeroInitialYawHasNoSpuriousAngularVelocity)
{
  auto msg = std::make_shared<nav_msgs::msg::Odometry>();
  msg->header.stamp = rclcpp::Time(static_cast<int64_t>(1e9));
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, 1.0);
  msg->pose.pose.orientation = tf2::toMsg(q);
  node->initPoseCallBack(msg);
  node->odomPriorCallBack(msg);
  tf();
  scan(1.0);
  node->rf2o_ref.current_scan_time = rclcpp::Time(static_cast<int64_t>(1.1e9), RCL_ROS_TIME);
  ASSERT_TRUE(node->rf2o_ref.deadReckon(rf2o::Pose3d::Identity()));
  EXPECT_NEAR(node->rf2o_ref.ang_speed, 0.0, 1e-9);
  EXPECT_FALSE(node->rf2o_ref.deadReckon(rf2o::Pose3d::Identity()));
}

TEST_F(Startup, RejectsFloatOverflowInDerivedPrior)
{
  odom(1.0, 0.0);
  tf();
  scan(1.0);
  odom(2.0, 1e40);
  node->rf2o_ref.current_scan_time = rclcpp::Time(static_cast<int64_t>(2e9), RCL_ROS_TIME);
  const auto previous = node->rf2o_ref.kai_loc_old_;
  EXPECT_FALSE(node->setOdomPrior());
  EXPECT_TRUE(node->rf2o_ref.kai_loc_old_.isApprox(previous));
  rf2o::Pose3d increment = rf2o::Pose3d::Identity();
  increment.translation().x() = 1e40;
  const auto pose = node->rf2o_ref.robot_pose_;
  EXPECT_FALSE(node->rf2o_ref.deadReckon(increment));
  EXPECT_TRUE(node->rf2o_ref.robot_pose_.isApprox(pose));
}

TEST_F(Startup, DropsScansOlderThanHistoryAndRejectsReorderedOdom)
{
  scan(1.0);
  odom(2.0, 2.0);
  EXPECT_TRUE(node->pending_scans.empty());
  odom(1.0, 9.0);
  ASSERT_EQ(node->odom_prior_buf.size(), 1u);
  EXPECT_DOUBLE_EQ(node->odom_prior_buf.front().x, 2.0);
}
}  // namespace

TEST(WarningCounts, SuppressedEventsAndInstances)
{
  rf2o::CountedWarnings first, second;
  const auto logger = rclcpp::get_logger("warning_test");
  RF2O_WARN(first, logger, "repeated_failure", "repeated failure %d", 1);
  const auto next = first.events.at("repeated_failure").next;
  for (int i = 0; i < 99; ++i)
    RF2O_WARN(first, logger, "repeated_failure", "repeated failure %d", i);
  EXPECT_EQ(first.events.at("repeated_failure").count, 100u);
  EXPECT_EQ(first.events.at("repeated_failure").next, next);
  RF2O_WARN(second, logger, "repeated_failure", "repeated failure %d", 2);
  EXPECT_EQ(second.events.at("repeated_failure").count, 1u);
  first.events.at("repeated_failure").next = std::chrono::steady_clock::time_point{};
  RF2O_WARN(first, logger, "repeated_failure", "repeated failure %d", 3);
  EXPECT_EQ(first.events.at("repeated_failure").count, 101u);
  RF2O_WARN(first, logger, "repeated_failure", "changed wording %d", 4);
  EXPECT_EQ(first.events.size(), 1u);
  EXPECT_EQ(first.events.at("repeated_failure").count, 102u);
  EXPECT_GT(first.events.at("repeated_failure").next, next);
}

TEST_F(Startup, SkippedScanWarningsKeepSuppressedCount)
{
  node->last_scan.scan_time = 0.1f;
  node->last_scan_stamp = rclcpp::Time(1000000000LL, RCL_ROS_TIME);
  for (int i = 1; i <= 100; ++i) {
    node->last_scan.header.stamp = rclcpp::Time(1000000000LL + i * 300000000LL);
    node->warnOnSkippedScan();
  }
  ASSERT_EQ(node->warnings.events.size(), 1u);
  EXPECT_EQ(node->warnings.events.at("scan_gap").count, 100u);
}
