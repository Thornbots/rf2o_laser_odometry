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
** Maintainer: Javier G. Monroy
* MAPIR group: https://mapir.isa.uma.es
*
* Modifications: Jeremie Deray & (see contributons on github)
******************************************************************************************** */

#ifndef CLaserOdometry2D_H
#define CLaserOdometry2D_H

// std header
#include <iostream>
#include <fstream>
#include <functional>
#include <numeric>
// ROS headers
#include <rclcpp/rclcpp.hpp>
#include "rf2o_laser_odometry/counted_warning.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose.hpp>
// Eigen headers
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include <eigen3/unsupported/Eigen/MatrixFunctions>

namespace rf2o {

template <typename T>
inline T sign(const T x) { return x<T(0) ? -1:1; }

template <typename Derived>
inline typename Eigen::MatrixBase<Derived>::Scalar
getYaw(const Eigen::MatrixBase<Derived>& r)
{
  return std::atan2( r(1, 0), r(0, 0) );
}

template<typename T>
inline Eigen::Matrix<T, 3, 3> matrixRollPitchYaw(const T roll,
                                                 const T pitch,
                                                 const T yaw)
{
  const Eigen::AngleAxis<T> ax = Eigen::AngleAxis<T>(roll,  Eigen::Matrix<T, 3, 1>::UnitX());
  const Eigen::AngleAxis<T> ay = Eigen::AngleAxis<T>(pitch, Eigen::Matrix<T, 3, 1>::UnitY());
  const Eigen::AngleAxis<T> az = Eigen::AngleAxis<T>(yaw,   Eigen::Matrix<T, 3, 1>::UnitZ());

  return (az * ay * ax).toRotationMatrix().matrix();
}

template<typename T>
inline Eigen::Matrix<T, 3, 3> matrixYaw(const T yaw)
{
  return matrixRollPitchYaw<T>(0, 0, yaw);
}

using Scalar = float;
using Pose2d = Eigen::Isometry2d;
using Pose3d = Eigen::Isometry3d;
using MatrixS31 = Eigen::Matrix<Scalar, 3, 1>;
using IncrementCov = Eigen::Matrix<Scalar, 3, 3>;

// How well the last odometryCalculation() went, from the matcher's own
// evidence only. Filled on every call, success or not.
struct MatchQuality
{
  enum class Failure { NONE, NO_LEVELS, FEW_POINTS, EIGENSOLVER, IMPLAUSIBLE_SPEED, GEOMETRY, TIMESTAMP };
  Failure failure = Failure::NONE;
  unsigned int levels_solved = 0;
  bool finest_level_solved = false;
  unsigned int valid_points = 0;   // at the finest level
  unsigned int points = 0;         // at the finest level
  // Last solved level's increment covariance, laser frame (x, y, yaw),
  // m^2 and rad^2 per scan.
  IncrementCov cov = IncrementCov::Zero();
  double speed = 0.0;              // robot-frame translation / scan gap, m/s
};

const char* failureName(MatchQuality::Failure f);

// A matched scan kept so later scans from nearly the same laser pose match
// against it instead of the scan before them; see the node's reference_scans.
struct ReferenceScan
{
  std::vector<Eigen::MatrixXf> range, xx, yy;  // its pyramid
  Pose3d laser_pose;           // odom frame, as matched
  Pose3d laser_pose_on_robot;  // extrinsic at its stamp
  rclcpp::Time stamp;
};


class CLaserOdometry2D: public rclcpp::Node
{
public:
  CountedWarnings warnings;

  CLaserOdometry2D();

  void init(const sensor_msgs::msg::LaserScan& scan,
            const geometry_msgs::msg::Pose& initial_robot_pose);

  bool is_initialized();

  // The matcher takes bearings from the span alone, as if centred on zero.
  static bool supportsGrid(const sensor_msgs::msg::LaserScan& scan);

  // Reject changes to the initialized angular grid before touching matcher state.
  bool acceptsScanGeometry(const sensor_msgs::msg::LaserScan& scan);

  // Match scan against ref, or the previous scan if null. A failed match
  // against ref leaves the pose where the previous scan put it.
  bool odometryCalculation(const sensor_msgs::msg::LaserScan& scan,
                           const ReferenceScan* ref = nullptr);

  // The last matched scan, as a reference for later scans.
  ReferenceScan currentReference() const;

  void setLaserPose(const Pose3d& laser_pose);

  // Laser motion since laser_pose_ for a robot increment, across any
  // extrinsic change (a panning head) since that pose was built.
  Pose3d laserIncrement(const Pose3d& robot_increment) const;

  const Pose3d& getIncrement() const;

  const IncrementCov& getIncrementCovariance() const;

  const MatchQuality& getMatchQuality() const { return quality_; }

  // Advance the pose by a robot-frame increment in place of a scan match,
  // e.g. wheel odometry's motion across a scan the matcher failed on.
  bool deadReckon(const Pose3d& robot_increment);

  // Discard a candidate that neither matching nor wheel fallback advanced.
  void discardScan();
  bool pending_scan_ = false;

  // A match whose robot translation over the scan gap exceeds this is
  // rejected as IMPLAUSIBLE_SPEED. 0 disables the check.
  double max_speed = 0.0;
  // A match over max_speed is kept up to this speed if accept_fast agrees; 0: never.
  double max_good_speed = 0.0;
  std::function<bool(const MatchQuality &)> accept_fast;
  // A scan whose finest level has fewer valid points than this fraction is
  // rejected as FEW_POINTS. 0 disables the check.
  double fail_valid_fraction = 0.0;

  Pose3d& getPose();
  const Pose3d& getPose() const;
  bool verbose, module_initialized, first_laser_scan;
  rclcpp::Time last_odom_time, current_scan_time;

  // Internal Data
  std::vector<Eigen::MatrixXf> range;
  std::vector<Eigen::MatrixXf> range_old;
  std::vector<Eigen::MatrixXf> range_inter;
  std::vector<Eigen::MatrixXf> range_warped;
  std::vector<Eigen::MatrixXf> xx;
  std::vector<Eigen::MatrixXf> xx_inter;
  std::vector<Eigen::MatrixXf> xx_old;
  std::vector<Eigen::MatrixXf> xx_warped;
  std::vector<Eigen::MatrixXf> yy;
  std::vector<Eigen::MatrixXf> yy_inter;
  std::vector<Eigen::MatrixXf> yy_old;
  std::vector<Eigen::MatrixXf> yy_warped;
  std::vector<Eigen::MatrixXf> transformations;

  Eigen::MatrixXf range_wf;
  Eigen::MatrixXf dtita;
  Eigen::MatrixXf dt;
  Eigen::MatrixXf rtita;
  Eigen::MatrixXf normx, normy, norm_ang;
  Eigen::MatrixXf weights;
  Eigen::MatrixXi null;

  Eigen::MatrixXf A,Aw;
  Eigen::MatrixXf B,Bw;

  MatrixS31 Var;	//3 unknowns: vx, vy, w
  IncrementCov cov_odo;

  //std::string LaserVarName;				//Name of the topic containing the scan lasers \laser_scan
  float fps;								//In Hz
  float fovh;								//Horizontal FOV
  unsigned int cols;
  unsigned int cols_i;
  unsigned int width;
  float scan_angle_min_ = 0.0f;
  float scan_angle_increment_ = 0.0f;
  float scan_angle_max_ = 0.0f;
  unsigned int ctf_levels;
  unsigned int image_level, level;
  unsigned int num_valid_range;
  unsigned int iter_irls;
  float g_mask[5];

  double lin_speed = 0.0, lat_speed = 0.0, ang_speed = 0.0;

  //rclcpp::wall	m_runtime;

  MatrixS31 kai_abs_;
  MatrixS31 kai_loc_;
  MatrixS31 kai_loc_old_;
  MatrixS31 kai_loc_level_;

  Pose3d last_increment_;
  Pose3d laser_pose_on_robot_;
  Pose3d laser_pose_on_robot_inv_;
  Pose3d laser_pose_on_robot_prev_;  // extrinsic laser_pose_ was built with
  Pose3d laser_pose_;
  Pose3d laser_oldpose_;
  Pose3d robot_pose_;
  Pose3d published_robot_pose_ = Pose3d::Identity();  // output only; never an anchor
  Pose3d robot_oldpose_;
  Pose3d robot_initial_pose_;

  // Pin the robot's heading to its initial pose after every match, for a
  // chassis that never rotates; see the fixed_heading node parameter.
  bool fixed_heading = false;

  bool test;
  std::vector<double> last_m_lin_speeds;
  std::vector<double> last_m_ang_speeds;

  // Methods
  bool match(const sensor_msgs::msg::LaserScan& scan);
  const ReferenceScan* reference_ = nullptr;
  Eigen::Matrix3f initial_warp_ = Eigen::Matrix3f::Identity();
  void createImagePyramid();
  void calculateCoord();
  void performWarping();
  void calculaterangeDerivativesSurface();
  void computeNormals();
  void computeWeights();
  void findNullPoints();
  bool solveSystemOneLevel();
  bool solveSystemNonLinear();
  bool filterLevelSolution();
  void PoseUpdate(const Eigen::Matrix3f& acu_trans);
  MatchQuality quality_;
  // High-water mark of attempted inputs, independent of the accepted reference.
  rclcpp::Time last_scan_time_;
  void Reset(const Pose3d& ini_pose/*, CObservation2DRangeScan scan*/);
};

} /* namespace rf2o */

#endif // CLaserOdometry2D_H
