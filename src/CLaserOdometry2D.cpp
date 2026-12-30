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

#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"

namespace rf2o {
namespace {

bool solveNormalEquations(const Eigen::MatrixXf& AtA, const Eigen::MatrixXf& AtB,
                          MatrixS31& solution)
{
  if (!AtA.allFinite() || !AtB.allFinite())
    return false;
  const Eigen::LDLT<Eigen::MatrixXf> decomposition(AtA);
  if (decomposition.info() != Eigen::Success ||
      !decomposition.vectorD().allFinite() || (decomposition.vectorD().array() <= 0.f).any())
    return false;
  solution = decomposition.solve(AtB);
  return decomposition.info() == Eigen::Success && solution.allFinite();
}

}  // namespace



/**
 * Constructor that inherits from Node
*/
CLaserOdometry2D::CLaserOdometry2D() :
  Node("CLaserOdometry2D"),
  verbose(false),
  module_initialized(false),
  first_laser_scan(true),
  last_increment_(Pose3d::Identity()),
  laser_pose_on_robot_(Pose3d::Identity()),
  laser_pose_on_robot_inv_(Pose3d::Identity()),
  laser_pose_on_robot_prev_(Pose3d::Identity()),
  laser_pose_(Pose3d::Identity()),
  laser_oldpose_(Pose3d::Identity()),
  robot_pose_(Pose3d::Identity()),
  robot_oldpose_(Pose3d::Identity())
{
  
}


/**
 * Sets the laser pose with respect the robot base_link, and its inverse
 * @param laser_pose is the transform between laser_frame_id and base_link
*/
void CLaserOdometry2D::setLaserPose(const Pose3d& laser_pose)
{
  laser_pose_on_robot_     = laser_pose;
  laser_pose_on_robot_inv_ = laser_pose_on_robot_.inverse();
}


Pose3d CLaserOdometry2D::laserIncrement(const Pose3d& robot_increment) const
{
  return laser_pose_on_robot_prev_.inverse() * robot_increment * laser_pose_on_robot_;
}


bool CLaserOdometry2D::is_initialized()
{
  return module_initialized;
}


/**
 * On the first laser scan, gets its parameters and initialize the node
 * 
*/
void CLaserOdometry2D::init(const sensor_msgs::msg::LaserScan& scan,
                            const geometry_msgs::msg::Pose& initial_robot_pose)
{
  // Obtain laser parametes
  RCLCPP_INFO(get_logger(), "Got first Laser Scan .... Configuring node");
  width = scan.ranges.size();         // Num of samples (size) of the scan laser
  scan_angle_min_ = scan.angle_min;
  scan_angle_increment_ = scan.angle_increment;
  scan_angle_max_ = scan.angle_max;
  cols = width;						            // Max resolution. Should be similar to the width parameter
  fovh = std::abs(scan.angle_max - scan.angle_min);  // Horizontal Laser's FOV
  ctf_levels = 5;                     // Coarse-to-Fine levels
  iter_irls  = 5;                     // Num iterations to solve iterative reweighted least squares

  // Set the robot initial pose in the "map" frame_id
  // Odometry estimation will carry out from this initial pose
  Pose3d robot_initial_pose = Pose3d::Identity();
  robot_initial_pose = Eigen::Quaterniond(initial_robot_pose.orientation.w,
                                          initial_robot_pose.orientation.x,
                                          initial_robot_pose.orientation.y,
                                          initial_robot_pose.orientation.z);
  robot_initial_pose.translation()(0) = initial_robot_pose.position.x;
  robot_initial_pose.translation()(1) = initial_robot_pose.position.y;

  //RCLCPP_INFO_STREAM(get_logger(), "[rf2o] Setting origin at:\n"<< robot_initial_pose.matrix());

  // Get the initial laser pose assuming laser is fixed with respect the base_link
  laser_pose_    = robot_initial_pose * laser_pose_on_robot_;
  laser_pose_on_robot_prev_ = laser_pose_on_robot_;
  robot_initial_pose_ = robot_initial_pose;
  robot_pose_ = robot_initial_pose;
  robot_oldpose_ = robot_initial_pose;
  published_robot_pose_ = robot_initial_pose;
  lin_speed = 0.0;
  ang_speed = 0.0;
  laser_oldpose_ = laser_pose_;


  // Init rf2o module (internal)
  //-----------------------------
  range_wf = Eigen::MatrixXf::Constant(1, width, 1);

  // Resize vectors according to coarse2fine levels
  transformations.resize(ctf_levels);
  for (unsigned int i = 0; i < ctf_levels; i++)
    transformations[i].resize(3, 3);

  // Resize pyramid
  unsigned int s, cols_i;
  const unsigned int pyr_levels = std::round(std::log2(round(float(width) / float(cols)))) + ctf_levels;
  range.resize(pyr_levels);
  range_old.resize(pyr_levels);
  range_inter.resize(pyr_levels);
  xx.resize(pyr_levels);
  xx_inter.resize(pyr_levels);
  xx_old.resize(pyr_levels);
  yy.resize(pyr_levels);
  yy_inter.resize(pyr_levels);
  yy_old.resize(pyr_levels);
  range_warped.resize(pyr_levels);
  xx_warped.resize(pyr_levels);
  yy_warped.resize(pyr_levels);

  for (unsigned int i = 0; i < pyr_levels; i++)
  {
    s = std::pow(2.f, int(i));
    cols_i = std::ceil(float(width) / float(s));

    range[i] = Eigen::MatrixXf::Constant(1, cols_i, 0.f);
    range_old[i] = Eigen::MatrixXf::Constant(1, cols_i, 0.f);
    range_inter[i].resize(1, cols_i);

    xx[i] = Eigen::MatrixXf::Constant(1, cols_i, 0.f);
    xx_old[i] = Eigen::MatrixXf::Constant(1, cols_i, 0.f);

    yy[i] = Eigen::MatrixXf::Constant(1, cols_i, 0.f);
    yy_old[i] = Eigen::MatrixXf::Constant(1, cols_i, 0.f);

    xx_inter[i].resize(1, cols_i);
    yy_inter[i].resize(1, cols_i);

    if (cols_i <= cols)
    {
      range_warped[i].resize(1, cols_i);
      xx_warped[i].resize(1, cols_i);
      yy_warped[i].resize(1, cols_i);
    }
  }

  dt.resize(1, cols);
  dtita.resize(1, cols);
  normx.resize(1, cols);
  normy.resize(1, cols);
  norm_ang.resize(1, cols);
  weights.resize(1, cols);

  null    = Eigen::MatrixXi::Constant(1, cols, 0);
  cov_odo = IncrementCov::Zero();

  fps = 1.f;		//In Hz
  num_valid_range = 0;

  //Compute gaussian mask
  g_mask[0] = 1.f / 16.f;
  g_mask[1] = 0.25f;
  g_mask[2] = 6.f / 16.f;
  g_mask[3] = g_mask[1];
  g_mask[4] = g_mask[0];

  kai_abs_     = MatrixS31::Zero();
  kai_loc_old_ = MatrixS31::Zero();

  module_initialized = true;
  last_odom_time = scan.header.stamp;   // the time of this first scan
  last_scan_time_ = last_odom_time;
  current_scan_time = last_odom_time;
  range_wf = Eigen::Map<const Eigen::MatrixXf>(scan.ranges.data(), width, 1);
  createImagePyramid();
  pending_scan_ = false;
}


const Pose3d& CLaserOdometry2D::getIncrement() const
{
  return last_increment_;
}


const Eigen::Matrix<float, 3, 3>& CLaserOdometry2D::getIncrementCovariance() const
{
  return cov_odo;
}


Pose3d& CLaserOdometry2D::getPose()
{
  return robot_pose_;
}


const Pose3d& CLaserOdometry2D::getPose() const
{
  return robot_pose_;
}


bool CLaserOdometry2D::supportsGrid(const sensor_msgs::msg::LaserScan& scan)
{
  // A full turn without its repeated endpoint is off centre by half an
  // increment, so allow one increment between the endpoints' magnitudes.
  return scan.angle_increment > 0.f && scan.angle_max > scan.angle_min &&
      std::abs(scan.angle_min + scan.angle_max) <= 1.01f * scan.angle_increment;
}


bool CLaserOdometry2D::acceptsScanGeometry(const sensor_msgs::msg::LaserScan& scan)
{
  if (module_initialized && scan.ranges.size() == width &&
      scan.angle_min == scan_angle_min_ &&
      scan.angle_increment == scan_angle_increment_ && scan.angle_max == scan_angle_max_)
    return true;

  RF2O_WARN(warnings, get_logger(), "scan_geometry",
    "Skipping scan: geometry differs from initialized grid "
    "(size=%zu min=%.9g increment=%.9g max=%.9g; expected %u %.9g %.9g %.9g)",
    scan.ranges.size(), scan.angle_min, scan.angle_increment, scan.angle_max,
    module_initialized ? width : 0u, scan_angle_min_, scan_angle_increment_, scan_angle_max_);
  return false;
}


/**
 * Performs multilevel odometry calculation from a pair of scan lasers (previous-current)
 * Odometry estimation in ROS is cumulative, that is, it adds incrementally to update the robot "odom"
 * @param scan the last laser scan received (will be compared with the previous one stored)
*/
bool CLaserOdometry2D::odometryCalculation(const sensor_msgs::msg::LaserScan& scan,
                                           const ReferenceScan* ref)
{
  const Pose3d pose = laser_pose_, extrinsic = laser_pose_on_robot_prev_;
  const rclcpp::Time time = last_odom_time;
  ReferenceScan accepted;
  if (ref)
    accepted = currentReference();
  reference_ = ref;
  const bool solved = match(scan);
  reference_ = nullptr;
  if (!solved && ref)
  {
    laser_pose_ = pose;
    laser_pose_on_robot_prev_ = extrinsic;
    last_odom_time = time;
    // discardScan() must restore the accepted consecutive pyramid, not the anchor.
    if (pending_scan_)
    {
      range_old = accepted.range;
      xx_old = accepted.xx;
      yy_old = accepted.yy;
    }
  }
  else if (ref)
  {
    // The constant-velocity prior is one scan's motion, from the previous
    // scan's pose, not the whole span since the reference.
    const Eigen::Vector3d d = laser_pose_.translation() - pose.translation();
    const double phi = rf2o::getYaw(laser_pose_.rotation());
    kai_loc_old_(0) = d.x() * std::cos(phi) + d.y() * std::sin(phi);
    kai_loc_old_(1) = -d.x() * std::sin(phi) + d.y() * std::cos(phi);
    kai_loc_old_(2) = std::remainder(phi - rf2o::getYaw(pose.rotation()), 2.0 * M_PI);
  }
  return solved;
}


ReferenceScan CLaserOdometry2D::currentReference() const
{
  return ReferenceScan{range, xx, yy, laser_pose_, laser_pose_on_robot_prev_, last_odom_time};
}


bool CLaserOdometry2D::match(const sensor_msgs::msg::LaserScan& scan)
{
  //=====================================
  //	DIFERENTIAL  ODOMETRY  MULTILEVEL
  //=====================================

  quality_ = MatchQuality();
  if (!acceptsScanGeometry(scan))
  {
    quality_.failure = MatchQuality::Failure::GEOMETRY;
    return false;
  }

  const rclcpp::Time scan_time(scan.header.stamp);
  if (scan_time <= last_scan_time_ || scan_time <= last_odom_time)
  {
    quality_.failure = MatchQuality::Failure::TIMESTAMP;
    return false;
  }
  current_scan_time = scan_time;
  last_scan_time_ = scan_time;

  // copy @param scan to internal variable (we already did it for the previous scan)
  range_wf = Eigen::Map<const Eigen::MatrixXf>(scan.ranges.data(), width, 1);

  // Keep record of times
  auto start = get_clock()->now();

  // Create pyramid from current scan
  createImagePyramid();
  pending_scan_ = true;
  if (reference_)
  {
    // Substitute anchor geometry; timing remains consecutive accepted scans.
    range_old = reference_->range;
    xx_old = reference_->xx;
    yy_old = reference_->yy;
    laser_pose_ = reference_->laser_pose;
    laser_pose_on_robot_prev_ = reference_->laser_pose_on_robot;
  }

  // Coarse-to-fine scheme (pyramid lvls)
  // An anchored head offset is known geometry, potentially a large turn.
  // Warp it out before solving small residual motion, including at level 0.
  initial_warp_.setIdentity();
  if (reference_)
  {
    const float yaw = kai_loc_old_(2) / fps;
    initial_warp_(0, 0) = initial_warp_(1, 1) = std::cos(yaw);
    initial_warp_(0, 1) = -std::sin(yaw);
    initial_warp_(1, 0) = std::sin(yaw);
    initial_warp_(0, 2) = kai_loc_old_(0) / fps;
    initial_warp_(1, 2) = kai_loc_old_(1) / fps;
  }
  for (unsigned int i=0; i<ctf_levels; i++)
  {
    // Clear previous computations
    transformations[i].setIdentity();

    // Keep record of current level (for other methods)
    level = i;
    unsigned int s = std::pow(2.f,int(ctf_levels-(i+1)));
    cols_i = std::ceil(float(cols)/float(s));
    image_level = ctf_levels - i + std::round(std::log2(std::round(float(width)/float(cols)))) - 1;

    // 1. Perform warping
    if (i == 0 && !reference_)
    {
      // No need for the first lvl
      range_warped[image_level] = range[image_level];
      xx_warped[image_level]    = xx[image_level];
      yy_warped[image_level]    = yy[image_level];
    }
    else
      performWarping();

    // 2. Calculate inter coords
    calculateCoord();

    // 3. Find null points
    findNullPoints();
    if (i == ctf_levels - 1)
    {
      quality_.valid_points = num_valid_range;
      quality_.points = cols_i > 2 ? cols_i - 2 : 0;  // findNullPoints skips both ends
    }

    // 4. Compute derivatives
    calculaterangeDerivativesSurface();

    // 5. Compute normals
    //computeNormals();

    // 6. Compute weights
    computeWeights();

    // 7. Solve odometry
    if (num_valid_range > 3)
    {
      if (!solveSystemNonLinear())
      {
        quality_.failure = MatchQuality::Failure::EIGENSOLVER;
        return false;
      }
      //solveSystemOneLevel();    //without robust-function
    }
    else
    {
      // Too few points to solve: this level's transform stays identity.
      // A scan where every level lands here is a failed match (below),
      // not zero motion.
      continue;
    }

    // 8. Filter solution
    if (!filterLevelSolution())
    {
      quality_.failure = MatchQuality::Failure::EIGENSOLVER;
      return false;
    }
    quality_.levels_solved++;
    quality_.finest_level_solved = (i == ctf_levels - 1);
    quality_.cov = cov_odo;
  } // end pyramid lvls

  if (quality_.levels_solved == 0)
  {
    quality_.failure = MatchQuality::Failure::NO_LEVELS;
    return false;
  }
  if (quality_.points > 0 &&
      double(quality_.valid_points) / quality_.points < fail_valid_fraction)
  {
    quality_.failure = MatchQuality::Failure::FEW_POINTS;
    return false;
  }

  Eigen::Matrix3f acu_trans;
  acu_trans = initial_warp_;
  for (unsigned int i=1; i<=ctf_levels; i++)
    acu_trans = transformations[i-1]*acu_trans;

  if (!acu_trans.allFinite())
  {
    quality_.failure = MatchQuality::Failure::EIGENSOLVER;
    return false;
  }

  // Physical plausibility of the robot's motion, not agreement with any
  // other odometry source.
  const double time_inc_sec = (current_scan_time - last_odom_time).seconds();
  if (time_inc_sec > 0.0)
  {
    // The full laser motion, so a panning head's own swing isn't speed.
    Pose3d laser_inc = Pose3d::Identity();
    laser_inc = rf2o::matrixYaw(static_cast<double>(std::atan2(acu_trans(1,0), acu_trans(0,0))));
    laser_inc.translation() << acu_trans(0,2), acu_trans(1,2), 0.0;
    const Pose3d candidate = laser_pose_ * laser_inc * laser_pose_on_robot_inv_;
    const Pose3d robot_inc = robot_pose_.inverse() * candidate;
    quality_.speed = robot_inc.translation().head<2>().norm() / time_inc_sec;
    if (!robot_inc.matrix().allFinite() || !std::isfinite(quality_.speed))
    {
      quality_.failure = MatchQuality::Failure::EIGENSOLVER;
      return false;
    }
    if (max_speed > 0.0 && quality_.speed > max_speed &&
        !(quality_.speed <= max_good_speed && accept_fast && accept_fast(quality_)))
    {
      quality_.failure = MatchQuality::Failure::IMPLAUSIBLE_SPEED;
      return false;
    }
  }

  // Get computation time 
  auto m_runtime = get_clock()->now() - start;
  RCLCPP_DEBUG(get_logger(), "execution time (ms): %f",
                m_runtime.seconds()*double(1000));

  // Update poses with the new odom
  PoseUpdate(acu_trans);

  return true;
}


void CLaserOdometry2D::discardScan()
{
  if (!pending_scan_)
    return;
  range.swap(range_old);
  xx.swap(xx_old);
  yy.swap(yy_old);
  setLaserPose(laser_pose_on_robot_prev_);
  pending_scan_ = false;
}

bool CLaserOdometry2D::deadReckon(const Pose3d& robot_increment)
{
  if (current_scan_time <= last_odom_time)
    return false;
  const Pose3d laser_inc = laserIncrement(robot_increment);
  const float yaw = rf2o::getYaw(laser_inc.rotation());
  Eigen::Matrix3f acu_trans;
  acu_trans << std::cos(yaw), -std::sin(yaw), laser_inc.translation()(0),
               std::sin(yaw),  std::cos(yaw), laser_inc.translation()(1),
               0.f, 0.f, 1.f;
  if (!robot_increment.matrix().allFinite() || !acu_trans.allFinite())
    return false;
  PoseUpdate(acu_trans);
  return true;
}


const char* failureName(MatchQuality::Failure f)
{
  switch (f)
  {
    case MatchQuality::Failure::NONE: return "none";
    case MatchQuality::Failure::NO_LEVELS: return "no_levels";
    case MatchQuality::Failure::FEW_POINTS: return "few_points";
    case MatchQuality::Failure::EIGENSOLVER: return "eigensolver";
    case MatchQuality::Failure::IMPLAUSIBLE_SPEED: return "implausible_speed";
    case MatchQuality::Failure::GEOMETRY: return "geometry";
    case MatchQuality::Failure::TIMESTAMP: return "timestamp";
  }
  return "unknown";
}


/**
 * Creates the Pyramid (multi-resolution) from the current laser range data
*/
void CLaserOdometry2D::createImagePyramid()
{
  // Push the scans back
  range_old.swap(range);
  xx_old.swap(xx);
  yy_old.swap(yy);

  // The number of levels of the pyramid does not always match the number of levels used
  // in the odometry computation (because we sometimes want to finish with lower resolutions)
  unsigned int pyr_levels = std::round(std::log2(std::round(float(width)/float(cols)))) + ctf_levels;

  // Generate Pyramid levels
  const float max_range_dif = 0.3f;
  for (unsigned int i = 0; i<pyr_levels; i++)
  {
    unsigned int s = std::pow(2.f,int(i));
    cols_i = std::ceil(float(width)/float(s));

    const unsigned int i_1 = i-1;

    // First level -> Filter (not downsampling);
    if (i == 0)
    {
      for (unsigned int u = 0; u < cols_i; u++)
      {
        const float dcenter = range_wf(u);

        // Inner pixels (avoid first and last points in the scan)
        if ((u>1)&&(u<cols_i-2))
        {
          if (std::isfinite(dcenter) && dcenter > 0.f)
          {
            float sum = 0.f;
            float weight = 0.f;

            for (int l=-2; l<3; l++)
            {
              const float abs_dif = std::abs(range_wf(u+l)-dcenter);
              if (abs_dif < max_range_dif)
              {
                const float aux_w = g_mask[2+l]*(max_range_dif - abs_dif);
                weight += aux_w;
                sum += aux_w*range_wf(u+l);
              }
            }
            range[i](u) = sum/weight;
          }
          else
            range[i](u) = 0.f;
        }

        // Boundary points 
        else
        {
          if (std::isfinite(dcenter) && dcenter > 0.f)
          {
            float sum = 0.f;
            float weight = 0.f;

            for (int l=-2; l<3; l++)
            {
              const int indu = u+l;
              if ((indu>=0)&&(indu<int(cols_i)))
              {
                const float abs_dif = std::abs(range_wf(indu)-dcenter);
                if (abs_dif < max_range_dif)
                {
                  const float aux_w = g_mask[2+l]*(max_range_dif - abs_dif);
                  weight += aux_w;
                  sum += aux_w*range_wf(indu);
                }
              }
            }
            range[i](u) = sum/weight;
          }
          else
            range[i](u) = 0.f;
        }
      }
    }

    // Second level and forth ->  Downsampling    
    else
    {
      for (unsigned int u = 0; u < cols_i; u++)
      {
        const int u2 = 2*u;
        const float dcenter = range[i_1](u2);

        // Inner pixels (avoid first/last point in the scan)
        if ((u>0)&&(u<cols_i-1))
        {
          if (dcenter > 0.f)
          {
            float sum = 0.f;
            float weight = 0.f;

            for (int l=-2; l<3; l++)
            {
              const float abs_dif = std::abs(range[i_1](u2+l)-dcenter);
              if (abs_dif < max_range_dif)
              {
                const float aux_w = g_mask[2+l]*(max_range_dif - abs_dif);
                weight += aux_w;
                sum += aux_w*range[i_1](u2+l);
              }
            }
            range[i](u) = sum/weight;
          }
          else
            range[i](u) = 0.f;

        }

        //Boundary
        else
        {
          if (dcenter > 0.f)
          {
            float sum = 0.f;
            float weight = 0.f;
            const unsigned int cols_i2 = range[i_1].cols();


            for (int l=-2; l<3; l++)
            {
              const int indu = u2+l;
              if ((indu>=0)&&(indu<int(cols_i2)))
              {
                const float abs_dif = std::abs(range[i_1](indu)-dcenter);
                if (abs_dif < max_range_dif)
                {
                  const float aux_w = g_mask[2+l]*(max_range_dif - abs_dif);
                  weight += aux_w;
                  sum += aux_w*range[i_1](indu);
                }
              }
            }
            range[i](u) = sum/weight;
          }
          else
            range[i](u) = 0.f;

        }
      }
    }

    // Calculate coordinates "xy" of the points
    for (unsigned int u = 0; u < cols_i; u++)
    {
      if (range[i](u) > 0.f)
      {
        const float tita = -0.5*fovh + float(u)*fovh/float(cols_i-1);
        xx[i](u) = range[i](u)*std::cos(tita);
        yy[i](u) = range[i](u)*std::sin(tita);
      }
      else
      {
        xx[i](u) = 0.f;
        yy[i](u) = 0.f;
      }
    }
  }
}


void CLaserOdometry2D::calculateCoord()
{
  for (unsigned int u = 0; u < cols_i; u++)
  {
    if ((range_old[image_level](u) == 0.f) || (range_warped[image_level](u) == 0.f))
    {
      range_inter[image_level](u) = 0.f;
      xx_inter[image_level](u)    = 0.f;
      yy_inter[image_level](u)    = 0.f;
    }
    else
    {
      range_inter[image_level](u) = 0.5f*(range_old[image_level](u) + range_warped[image_level](u));
      xx_inter[image_level](u)    = 0.5f*(xx_old[image_level](u)    + xx_warped[image_level](u));
      yy_inter[image_level](u)    = 0.5f*(yy_old[image_level](u)    + yy_warped[image_level](u));
    }
  }
}


void CLaserOdometry2D::calculaterangeDerivativesSurface()
{
  //The gradient size ir reserved at the maximum size (at the constructor)

  //Compute connectivity

  //Defined in a different way now, without inversion
  rtita = Eigen::MatrixXf::Constant(1, cols_i, 1.f);

  for (unsigned int u = 0; u < cols_i-1; u++)
  {
    float dista = xx_inter[image_level](u+1) - xx_inter[image_level](u);
    dista *= dista;
    float distb = yy_inter[image_level](u+1) - yy_inter[image_level](u);
    distb *= distb;
    const float dist = dista + distb;

    if (dist  > 0.f)
      rtita(u) = std::sqrt(dist);
  }

  //Spatial derivatives
  for (unsigned int u = 1; u < cols_i-1; u++)
    dtita(u) = (rtita(u-1)*(range_inter[image_level](u+1)-
                range_inter[image_level](u)) + rtita(u)*(range_inter[image_level](u) -
        range_inter[image_level](u-1)))/(rtita(u)+rtita(u-1));

  dtita(0) = dtita(1);
  dtita(cols_i-1) = dtita(cols_i-2);

  //Temporal derivative
  for (unsigned int u = 0; u < cols_i; u++)
    dt(u) = fps*(range_warped[image_level](u) - range_old[image_level](u));


  //Apply median filter to the range derivatives
  //MatrixXf dtitamed = dtita, dtmed = dt;
  //vector<float> svector(3);
  //for (unsigned int u=1; u<cols_i-1; u++)
  //{
  //	svector.at(0) = dtita(u-1); svector.at(1) = dtita(u); svector.at(2) = dtita(u+1);
  //	std::sort(svector.begin(), svector.end());
  //	dtitamed(u) = svector.at(1);

  //	svector.at(0) = dt(u-1); svector.at(1) = dt(u); svector.at(2) = dt(u+1);
  //	std::sort(svector.begin(), svector.end());
  //	dtmed(u) = svector.at(1);
  //}

  //dtitamed(0) = dtitamed(1);
  //dtitamed(cols_i-1) = dtitamed(cols_i-2);
  //dtmed(0) = dtmed(1);
  //dtmed(cols_i-1) = dtmed(cols_i-2);

  //dtitamed.swap(dtita);
  //dtmed.swap(dt);
}

void CLaserOdometry2D::computeNormals()
{
  normx.setConstant(1, cols, 0.f);
  normy.setConstant(1, cols, 0.f);
  norm_ang.setConstant(1, cols, 0.f);

  const float incr_tita = fovh/float(cols_i-1);
  for (unsigned int u=0; u<cols_i; u++)
  {
    if (null(u) == 0.f)
    {
      const float tita = -0.5f*fovh + float(u)*incr_tita;
      const float alfa = -std::atan2(2.f*dtita(u), 2.f*range[image_level](u)*incr_tita);
      norm_ang(u) = tita + alfa;
      if (norm_ang(u) < -M_PI)
        norm_ang(u) += 2.f*M_PI;
      else if (norm_ang(u) < 0.f)
        norm_ang(u) += M_PI;
      else if (norm_ang(u) > M_PI)
        norm_ang(u) -= M_PI;

      normx(u) = std::cos(tita + alfa);
      normy(u) = std::sin(tita + alfa);
    }
  }
}

void CLaserOdometry2D::computeWeights()
{
  //The maximum weight size is reserved at the constructor
  weights.setConstant(1, cols, 0.f);

  //Parameters for error_linearization
  const float kdtita = 1.f;
  const float kdt = kdtita / (fps*fps);
  const float k2d = 0.2f;

  for (unsigned int u = 1; u < cols_i-1; u++)
    if (null(u) == 0)
    {
      //							Compute derivatives
      //-----------------------------------------------------------------------
      const float ini_dtita = range_old[image_level](u+1) - range_old[image_level](u-1);
      const float final_dtita = range_warped[image_level](u+1) - range_warped[image_level](u-1);

      const float dtitat = ini_dtita - final_dtita;
      const float dtita2 = dtita(u+1) - dtita(u-1);

      const float w_der = kdt*(dt(u)*dt(u)) +
          kdtita*(dtita(u)*dtita(u)) +
          k2d*(std::abs(dtitat) + std::abs(dtita2));

      weights(u) = std::sqrt(1.f/w_der);
    }

  const float inv_max = 1.f / weights.maxCoeff();
  weights = inv_max*weights;
}

void CLaserOdometry2D::findNullPoints()
{
  //Size of null matrix is set to its maximum size (constructor)
  num_valid_range = 0;

  for (unsigned int u = 1; u < cols_i-1; u++)
  {
    if (range_inter[image_level](u) == 0.f)
      null(u) = 1;
    else
    {
      num_valid_range++;
      null(u) = 0;
    }
  }
}

// Solves the system without considering any robust-function
bool CLaserOdometry2D::solveSystemOneLevel()
{
  A.resize(num_valid_range, 3);
  B.resize(num_valid_range, 1);

  unsigned int cont = 0;
  const float kdtita = (cols_i-1)/fovh;

  //Fill the matrix A and the vector B
  //The order of the variables will be (vx, vy, wz)

  for (unsigned int u = 1; u < cols_i-1; u++)
    if (null(u) == 0)
    {
      // Precomputed expressions
      const float tw = weights(u);
      const float tita = -0.5*fovh + u/kdtita;

      //Fill the matrix A
      A(cont, 0) = tw*(std::cos(tita) + dtita(u)*kdtita*std::sin(tita)/range_inter[image_level](u));
      A(cont, 1) = tw*(std::sin(tita) - dtita(u)*kdtita*std::cos(tita)/range_inter[image_level](u));
      A(cont, 2) = tw*(-yy[image_level](u)*std::cos(tita) + xx[image_level](u)*std::sin(tita) - dtita(u)*kdtita);
      B(cont, 0) = tw*(-dt(u));

      cont++;
    }

  //Solve the linear system of equations using a minimum least squares method
  Eigen::MatrixXf AtA, AtB;
  AtA = A.transpose()*A;
  AtB = A.transpose()*B;
  if (!solveNormalEquations(AtA, AtB, Var))
    return false;

  //Covariance matrix calculation 	Cov Order -> vx,vy,wz
  Eigen::MatrixXf res(num_valid_range,1);
  res = A*Var - B;
  cov_odo = (1.f/float(num_valid_range-3))*AtA.inverse()*res.squaredNorm();

  kai_loc_level_ = Var;
  return cov_odo.allFinite();
}

// Solves the system by considering the Cauchy M-estimator robust-function
bool CLaserOdometry2D::solveSystemNonLinear()
{
  A.resize(num_valid_range, 3); Aw.resize(num_valid_range, 3);
  B.resize(num_valid_range, 1); Bw.resize(num_valid_range, 1);
  unsigned int cont = 0;
  const float kdtita = float(cols_i-1)/fovh;

  //Fill the matrix A and the vector B
  //The order of the variables will be (vx, vy, wz)

  for (unsigned int u = 1; u < cols_i-1; u++)
    if (null(u) == 0)
    {
      // Precomputed expressions
      const float tw = weights(u);
      const float tita = -0.5*fovh + u/kdtita;

      //Fill the matrix A
      A(cont, 0) = tw*(std::cos(tita) + dtita(u)*kdtita*std::sin(tita)/range_inter[image_level](u));
      A(cont, 1) = tw*(std::sin(tita) - dtita(u)*kdtita*std::cos(tita)/range_inter[image_level](u));
      A(cont, 2) = tw*(-yy[image_level](u)*std::cos(tita) + xx[image_level](u)*std::sin(tita) - dtita(u)*kdtita);
      B(cont, 0) = tw*(-dt(u));

      cont++;
    }

  //Solve the linear system of equations using a minimum least squares method
  Eigen::MatrixXf AtA, AtB;
  AtA = A.transpose()*A;
  AtB = A.transpose()*B;
  if (!solveNormalEquations(AtA, AtB, Var))
    return false;

  //Covariance matrix calculation 	Cov Order -> vx,vy,wz
  Eigen::MatrixXf res(num_valid_range,1);
  res = A*Var - B;
  //cout << endl << "max res: " << res.maxCoeff();
  //cout << endl << "min res: " << res.minCoeff();

  ////Compute the energy
  //Compute the average dt
  float aver_dt = 0.f, aver_res = 0.f; unsigned int ind = 0;
  for (unsigned int u = 1; u < cols_i-1; u++)
    if (null(u) == 0)
    {
      aver_dt  += std::abs(dt(u));
      aver_res += std::abs(res(ind++));
    }
  aver_dt /= cont; aver_res /= cont;
  //    printf("\n Aver dt = %f, aver res = %f", aver_dt, aver_res);


  const float k = 10.f/aver_dt; //200
  //float energy = 0.f;
  //for (unsigned int i=0; i<res.rows(); i++)
  //	energy += log(1.f + mrpt::math::square(k*res(i)));
  //printf("\n\nEnergy(0) = %f", energy);

  //Solve iterative reweighted least squares
  //===================================================================
  for (unsigned int i=1; i<=iter_irls; i++)
  {
    cont = 0;

    for (unsigned int u = 1; u < cols_i-1; u++)
      if (null(u) == 0)
      {
        const float res_weight = std::sqrt(1.f/(1.f + ((k*res(cont))*(k*res(cont)))));

        //Fill the matrix Aw
        Aw(cont,0) = res_weight*A(cont,0);
        Aw(cont,1) = res_weight*A(cont,1);
        Aw(cont,2) = res_weight*A(cont,2);
        Bw(cont)   = res_weight*B(cont);
        cont++;
      }

    //Solve the linear system of equations using a minimum least squares method
    AtA = Aw.transpose()*Aw;
    AtB = Aw.transpose()*Bw;
    if (!solveNormalEquations(AtA, AtB, Var))
      return false;
    res = A*Var - B;

    ////Compute the energy
    //energy = 0.f;
    //for (unsigned int j=0; j<res.rows(); j++)
    //	energy += log(1.f + mrpt::math::square(k*res(j)));
    //printf("\nEnergy(%d) = %f", i, energy);
  }

  cov_odo = (1.f/float(num_valid_range-3))*AtA.inverse()*res.squaredNorm();
  kai_loc_level_ = Var;

  //RCLCPP_INFO_STREAM(get_logger(), "[rf2o] COV_ODO:\n" << cov_odo);
  return cov_odo.allFinite();
}

void CLaserOdometry2D::Reset(const Pose3d& ini_pose/*, CObservation2DRangeScan scan*/)
{
  //Set the initial pose
  laser_pose_    = ini_pose;
  laser_oldpose_ = ini_pose;

  //readLaser(scan);
  createImagePyramid();
}

/**
 * Performs warping on the scan points of the current pyramid lvl(coarse2fine)
*/
void CLaserOdometry2D::performWarping()
{
  Eigen::Matrix3f acu_trans;

  acu_trans = initial_warp_;
  for (unsigned int i=1; i<=level; i++)
    acu_trans = transformations[i-1]*acu_trans;

  Eigen::MatrixXf wacu = Eigen::MatrixXf::Constant(1, cols_i, 0.f);

  range_warped[image_level].setConstant(1, cols_i, 0.f);

  const float cols_lim = float(cols_i-1);
  const float kdtita = cols_lim/fovh;

  for (unsigned int j = 0; j<cols_i; j++)
  {
    if (range[image_level](j) > 0.f)
    {
      //Transform point to the warped reference frame
      const float x_w = acu_trans(0,0)*xx[image_level](j) + acu_trans(0,1)*yy[image_level](j) + acu_trans(0,2);
      const float y_w = acu_trans(1,0)*xx[image_level](j) + acu_trans(1,1)*yy[image_level](j) + acu_trans(1,2);
      const float tita_w = std::atan2(y_w, x_w);
      const float range_w = std::sqrt(x_w*x_w + y_w*y_w);

      //Calculate warping
      const float uwarp = kdtita*(tita_w + 0.5*fovh);

      //The warped pixel (which is not integer in general) contributes to all the surrounding ones
      if (( uwarp >= 0.f)&&( uwarp < cols_lim))
      {
        const int uwarp_l = uwarp;
        const int uwarp_r = uwarp_l + 1;
        const float delta_r = float(uwarp_r) - uwarp;
        const float delta_l = uwarp - float(uwarp_l);

        //Very close pixel
        if (std::abs(std::round(uwarp) - uwarp) < 0.05f)
        {
          range_warped[image_level]((int)round(uwarp)) += range_w;
          wacu((int)std::round(uwarp)) += 1.f;
        }
        else
        {
          // Anchored subpixel motion needs linear interpolation; squared
          // weights bias repeated short translations before reanchoring.
          const float w_r = reference_ ? delta_l : delta_l*delta_l;
          range_warped[image_level](uwarp_r) += w_r*range_w;
          wacu(uwarp_r) += w_r;

          const float w_l = reference_ ? delta_r : delta_r*delta_r;
          range_warped[image_level](uwarp_l) += w_l*range_w;
          wacu(uwarp_l) += w_l;
        }
      }
    }
  }

  //Scale the averaged range and compute coordinates
  for (unsigned int u = 0; u<cols_i; u++)
  {
    if (wacu(u) > 0.f)
    {
      const float tita = -0.5f*fovh + float(u)/kdtita;
      range_warped[image_level](u) /= wacu(u);
      xx_warped[image_level](u) = range_warped[image_level](u)*std::cos(tita);
      yy_warped[image_level](u) = range_warped[image_level](u)*std::sin(tita);
    }
    else
    {
      range_warped[image_level](u) = 0.f;
      xx_warped[image_level](u) = 0.f;
      yy_warped[image_level](u) = 0.f;
    }
  }
}

bool CLaserOdometry2D::filterLevelSolution()
{
  if (!kai_loc_level_.allFinite() || !kai_loc_old_.allFinite() ||
      !std::isfinite(fps) || fps <= 0.f || !cov_odo.allFinite() ||
      !cov_odo.isApprox(cov_odo.transpose()))
    return false;

  //		Calculate Eigenvalues and Eigenvectors
  //----------------------------------------------------------
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXf> eigensolver(cov_odo);
  if (eigensolver.info() != Eigen::Success ||
      !eigensolver.eigenvalues().allFinite() || !eigensolver.eigenvectors().allFinite() ||
      (eigensolver.eigenvalues().array() < 0.f).any())
  {
    RF2O_WARN(warnings, get_logger(), "eigensolver", "WARNING: Eigensolver couldn't find a solution. Pose is not updated");
    return false;
  }

  //First, we have to describe both the new linear and angular speeds in the "eigenvector" basis
  //-------------------------------------------------------------------------------------------------
  Eigen::Matrix<float,3,3> Bii;
  Eigen::Matrix<float,3,1> kai_b;
  Bii = eigensolver.eigenvectors();

  kai_b = Bii.colPivHouseholderQr().solve(kai_loc_level_);

  if (!kai_b.allFinite() || !kai_loc_level_.isApprox(Bii*kai_b, 1e-5))
    return false;

  //Second, we have to describe both the old linear and angular speeds in the "eigenvector" basis too
  //-------------------------------------------------------------------------------------------------
  MatrixS31 kai_loc_sub;

  //Important: we have to substract the solutions from previous levels
  Eigen::Matrix3f acu_trans;
  acu_trans = initial_warp_;
  for (unsigned int i=0; i<level; i++)
    acu_trans = transformations[i]*acu_trans;

  if (reference_)
  {
    // Corrections multiply on the left: the remaining prior is P * A^-1.
    const Eigen::Matrix3f residual = initial_warp_ * acu_trans.inverse();
    kai_loc_sub << fps * residual(0, 2), fps * residual(1, 2),
        fps * std::atan2(residual(1, 0), residual(0, 0));
  }
  else
  {
    kai_loc_sub(0) = -fps*acu_trans(0,2);
    kai_loc_sub(1) = -fps*acu_trans(1,2);
    kai_loc_sub(2) = -fps*std::atan2(acu_trans(1,0), acu_trans(0,0));
    kai_loc_sub += kai_loc_old_;
  }
  if (!acu_trans.allFinite() || !kai_loc_sub.allFinite())
    return false;

  Eigen::Matrix<float,3,1> kai_b_old;
  kai_b_old = Bii.colPivHouseholderQr().solve(kai_loc_sub);

  if (!kai_b_old.allFinite() || !kai_loc_sub.isApprox(Bii*kai_b_old, 1e-5))
    return false;

  //Filter speed
  const float cf = 15e3f*std::exp(-float(int(level))),
              df = 0.05f*std::exp(-float(int(level)));

  Eigen::Matrix<float,3,1> kai_b_fil;
  for (unsigned int i=0; i<3; i++)
  {
    kai_b_fil(i) = (kai_b(i) + (cf*eigensolver.eigenvalues()(i,0) + df)*kai_b_old(i))/(1.f + cf*eigensolver.eigenvalues()(i,0) + df);
    //kai_b_fil_f(i,0) = (1.f*kai_b(i,0) + 0.f*kai_b_old_f(i,0))/(1.0f + 0.f);
  }

  if (!kai_b_fil.allFinite())
    return false;

  //Transform filtered speed to local reference frame and compute transformation
  Eigen::Matrix<float, 3, 1> kai_loc_fil = Bii.inverse().colPivHouseholderQr().solve(kai_b_fil);

  if (!kai_loc_fil.allFinite() || !kai_b_fil.isApprox(Bii.inverse()*kai_loc_fil, 1e-5))
    return false;

  //transformation
  const float incrx = kai_loc_fil(0)/fps;
  const float incry = kai_loc_fil(1)/fps;
  const float rot   = kai_loc_fil(2)/fps;

  transformations[level](0,0) = std::cos(rot);
  transformations[level](0,1) = -std::sin(rot);
  transformations[level](1,0) = std::sin(rot);
  transformations[level](1,1) = std::cos(rot);
  transformations[level](0,2) = incrx;
  transformations[level](1,2) = incry;

  return transformations[level].allFinite();
}


/**
 * Updates the laser and robot poses after analyzing the last scan
 * To do so, we need to analyze the coarse2fine pyramid
*/
void CLaserOdometry2D::PoseUpdate(const Eigen::Matrix3f& acu_trans)
{
  pending_scan_ = false;
  //				Compute kai_loc and kai_abs
  //--------------------------------------------------------
  kai_loc_(0) = fps*acu_trans(0,2);
  kai_loc_(1) = fps*acu_trans(1,2);

  kai_loc_(2) = fps*std::atan2(acu_trans(1,0), acu_trans(0,0));

  //cout << endl << "Arc cos (incr tita): " << kai_loc_(2);

  float phi = rf2o::getYaw(laser_pose_.rotation());

  kai_abs_(0) = kai_loc_(0)*std::cos(phi) - kai_loc_(1)*std::sin(phi);
  kai_abs_(1) = kai_loc_(0)*std::sin(phi) + kai_loc_(1)*std::cos(phi);
  kai_abs_(2) = kai_loc_(2);


  //						Update poses
  //-------------------------------------------------------
  laser_oldpose_ = laser_pose_;

  //  Eigen::Matrix3f aux_acu = acu_trans;
  Pose3d pose_aux_2D = Pose3d::Identity();

  pose_aux_2D = rf2o::matrixYaw(double(kai_loc_(2)/fps));
  pose_aux_2D.translation()(0) = acu_trans(0,2);
  pose_aux_2D.translation()(1) = acu_trans(1,2);

  laser_pose_ = laser_pose_ * pose_aux_2D;

  // The matched yaw increment still steers this step's translation, but a
  // chassis that cannot turn keeps its heading, so accumulated yaw error
  // never rotates later translation. The laser pose is rebuilt through the
  // live extrinsic, which also tracks a lidar on a panning head.
  if (fixed_heading)
  {
    Pose3d robot_pose = laser_pose_ * laser_pose_on_robot_inv_;
    robot_pose.linear() = robot_initial_pose_.linear();
    laser_pose_ = robot_pose * laser_pose_on_robot_;
  }

  last_increment_ = pose_aux_2D;
  laser_pose_on_robot_prev_ = laser_pose_on_robot_;

  //				Compute kai_loc_old
  //-------------------------------------------------------
  phi = rf2o::getYaw(laser_pose_.rotation());
  kai_loc_old_(0) =  kai_abs_(0)*std::cos(phi) + kai_abs_(1)*std::sin(phi);
  kai_loc_old_(1) = -kai_abs_(0)*std::sin(phi) + kai_abs_(1)*std::cos(phi);
  kai_loc_old_(2) =  kai_abs_(2);

  RCLCPP_DEBUG(get_logger(), "Laser odom [x,y,yaw]=[%f %f %f]",
                laser_pose_.translation()(0),
                laser_pose_.translation()(1),
                rf2o::getYaw(laser_pose_.rotation()));

  // Compose Transformations (robot odom)
  robot_pose_ = laser_pose_ * laser_pose_on_robot_inv_;
  const Pose3d previous_output = published_robot_pose_;
  published_robot_pose_ = robot_pose_;
  // Tuned for parked-head rebinning/occlusion noise: 8 mm threshold and
  // equal weights give one scan of output lag at low constant speed.
  // Raw poses must seed the chain and anchors without this lag.
  constexpr double small_increment_m = 0.008;
  constexpr double output_weight = 0.5;
  if (reference_ && (robot_pose_.translation() - robot_oldpose_.translation()).head<2>().norm() <
      small_increment_m)
    published_robot_pose_.translation() = output_weight * robot_pose_.translation() +
        (1.0 - output_weight) * previous_output.translation();

  RCLCPP_DEBUG(get_logger(), "Robot-base odom [x,y,yaw]=[%f %f %f]",
                robot_pose_.translation()(0),
                robot_pose_.translation()(1),
                rf2o::getYaw(robot_pose_.rotation()));

  // Twist spans consecutive published poses, regardless of the scan anchor.
  const double time_inc_sec = (current_scan_time - last_odom_time).seconds();
  const Eigen::Vector3d velocity = published_robot_pose_.linear().transpose() *
      (published_robot_pose_.translation() - previous_output.translation()) / time_inc_sec;
  lin_speed = velocity.x();
  lat_speed = velocity.y();
  ang_speed = std::remainder(rf2o::getYaw(robot_pose_.rotation()) -
      rf2o::getYaw(robot_oldpose_.rotation()), 2.0 * M_PI) / time_inc_sec;
  last_odom_time = current_scan_time;
  robot_oldpose_ = robot_pose_;

  //filter speeds
  /*
    last_m_lin_speeds.push_back(lin_speed);
    if (last_m_lin_speeds.size()>4)
        last_m_lin_speeds.erase(last_m_lin_speeds.begin());
    double sum = std::accumulate(last_m_lin_speeds.begin(), last_m_lin_speeds.end(), 0.0);
    lin_speed = sum / last_m_lin_speeds.size();

    last_m_ang_speeds.push_back(ang_speed);
    if (last_m_ang_speeds.size()>4)
        last_m_ang_speeds.erase(last_m_ang_speeds.begin());
    double sum2 = std::accumulate(last_m_ang_speeds.begin(), last_m_ang_speeds.end(), 0.0);
    ang_speed = sum2 / last_m_ang_speeds.size();
    */
}

} /* namespace rf2o */
