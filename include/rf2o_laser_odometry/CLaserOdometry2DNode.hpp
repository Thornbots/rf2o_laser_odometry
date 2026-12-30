#include "rf2o_laser_odometry/counted_warning.hpp"
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"

#include <tf2/convert.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2/impl/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>

#include <algorithm>
#include <cstring>
#include <deque>
#include <string>
#include <stdexcept>
#include <vector>

namespace rf2o {

class CLaserOdometry2DNode : public rclcpp::Node
{
public:
  CountedWarnings warnings;
  explicit CLaserOdometry2DNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  enum class Tier { GOOD, DEGRADED, FAILED };

  void process();
  void publish(const Eigen::Matrix2d &position_cov);
  bool setLaserPoseFromTf(bool allow_latest = false);
  void warnOnSkippedScan();

  // Params & vars
  CLaserOdometry2D    rf2o_ref;
  bool                publish_tf;
  rclcpp::Time        last_scan_stamp{0, 0, RCL_ROS_TIME};
  double              min_scan_gap = 0.0;
  // Reported measurement uncertainty (variances, not standard deviations)
  // for the published Odometry. Left at zero these read as "infinitely
  // certain" to any downstream Kalman filter -- see publish().
  double              position_covariance;
  double              yaw_covariance;
  double              linear_velocity_covariance;
  double              angular_velocity_covariance;
  std::string         laser_scan_topic;
  std::string         odom_topic;
  std::string         base_frame_id;
  std::string         odom_frame_id;
  std::string         init_pose_from_topic;
  std::string         odom_prior_topic;

  // Match confidence; see README.md. Signals are always computed and
  // published on <odom_topic>/quality; confidence_enabled applies them.
  bool                confidence_enabled;
  double              min_valid_fraction;     // below: degraded
  double              fail_valid_fraction;    // below: failed
  double              max_match_sigma;        // m, per axis; above: degraded
  double              max_speed;              // m/s; above: failed
  double              max_good_speed;         // m/s; a good match may read up to this; 0: max_speed
  double              max_extrinsic_age;      // s the latest extrinsic may trail the scan
  double              extrinsic_lookahead_s = 0.0;  // sim: wait for TF this far past the scan stamp
  double              degraded_position_variance;  // m^2, added per weak axis
  double              failed_variance_rate;   // m^2/s while failed
  double              max_failed_variance;    // m^2 cap
  int                 recovery_matches;       // good matches to shed it
  double              failed_extra = 0.0;     // current added variance, m^2
  rclcpp::Time        last_failed_scan_stamp{0, 0, RCL_ROS_TIME};
  double              recovery_step = 0.0;
  bool                extrinsic_stale = false;
  double              extrinsic_age = 0.0;    // s behind the scan; -1 if lookups failed
  double              last_gap_periods = 0.0;
  bool                has_odom_prior = false;
  Pose3d              odom_prior_increment = Pose3d::Identity();

  sensor_msgs::msg::LaserScan                     last_scan;
  bool                                            GT_pose_initialized;
  std::shared_ptr<tf2_ros::Buffer>                buffer_;
  std::shared_ptr<tf2_ros::TransformListener>     tf_listener_;  
  std::unique_ptr<tf2_ros::TransformBroadcaster>  odom_broadcaster;
  nav_msgs::msg::Odometry                         initial_robot_pose;

  // Subscriptions & Publishers
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr  laser_sub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr      initPose_sub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr      odom_prior_sub;

  // Recent odom_prior_topic poses (stamp s, x, y, yaw, speed), oldest first.
  struct OdomSample { double t, x, y, yaw, speed = 0.0; };
  std::deque<OdomSample>                                        odom_prior_buf;
  bool reject_odom_steps = true;
  bool odom_restarted = false;  // until a scan is accepted with the new odometry
  static bool odomStepped(const OdomSample &a, const OdomSample &b);
  bool odomPriorAt(double t, OdomSample &out) const;
  bool setOdomPrior();
  void drainPendingScans();
  void resetClockHistory(double stamp);
  bool retiredClockStamp(double stamp);
  bool pose_initialized_once = false;
  double reset_stamp = -1.0;
  double retired_epoch_end = -1.0;
  rclcpp::Time reset_clock_time{0, 0, RCL_ROS_TIME};
  std::deque<sensor_msgs::msg::LaserScan::SharedPtr> pending_scans;
  rclcpp::TimerBase::SharedPtr pending_timer;
  int64_t newest_scan_stamp = -1;
  OdomSample matched_prior{};
  bool have_matched_prior = false;

  // Reference scans; see README.md. Each keeps the odom prior and robot
  // position at its stamp, to seed matches and drop it once the robot moves.
  struct Reference { ReferenceScan scan; OdomSample odom; Eigen::Vector2d robot_xy; };
  bool                reference_scans;
  double              reference_max_offset;   // m rf2o may move from one
  double              reference_still_distance;  // m odom may wander while parked
  double              reference_still_time;   // s odom must stay put first
  double              reference_max_age;      // s before refreshing the parked anchor
  OdomSample          still_odom{};
  double              still_since = -1.0;     // s; -1 without odom
  std::vector<Reference>                                        references;
  bool parked();
  const Reference *findReference() const;
  bool seedFromReference(const Reference &ref);
  void updateReferences(Tier tier, const Reference *used);
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr         odom_pub;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr quality_pub;

  static Eigen::Vector2d matchSigma(const MatchQuality &q);
  Tier classify(bool solved, const MatchQuality &q, const Eigen::Vector2d &sigma,
                std::string &reason) const;
  void publishQuality(Tier tier, const std::string &reason, const MatchQuality &q,
                      const Eigen::Vector2d &sigma, const char *increment);

  // CallBacks
  void LaserCallBack(const sensor_msgs::msg::LaserScan::SharedPtr new_scan);
  void initPoseCallBack(const nav_msgs::msg::Odometry::SharedPtr new_initPose);
  void odomPriorCallBack(const nav_msgs::msg::Odometry::SharedPtr msg);
};

}  // namespace rf2o
