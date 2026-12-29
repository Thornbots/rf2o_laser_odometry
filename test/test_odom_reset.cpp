#include "startup_fixture.hpp"

#include <algorithm>
#include <functional>
#include <map>
#include <string>
#include <limits>

// An MCB reboot restarts raw odometry at zero. rf2o must not take that as motion,
// and must produce exactly the same poses as before for everything else.
namespace
{
using rf2o_test::Startup;
using rf2o_test::stampAt;

struct Drive
{
  double end = 5.0;                                            // s
  std::function<double(double)> x = [](double) {return 0.0;};  // true position, m
  std::function<double(double)> v = [](double) {return 0.0;};  // reported speed, m/s
  std::function<double(double)> raw;                           // raw odometry; default x
  std::function<double(double)> head = [](double) {return 0.0;};
  std::function<double(double)> scan_head;                     // true head; default head
  std::function<bool(double)> silent = [](double) {return false;};  // no odometry or head TF
  std::function<double(double)> delay = [](double) {return 0.0;};   // odometry arrival, s
};

class OdomReset : public Startup
{
protected:
  // A 12.6 x 8.2 m field with four obstacles, seen by a lidar 0.22 m off the head axis.
  void fieldScan(double t, double x, double head, bool blank = false)
  {
    static const double boxes[][4] = {{-4.6, 0.6, -3.4, 0.9}, {-1.2, -1.6, -0.9, -0.4},
      {0.9, 0.5, 1.2, 1.6}, {3.2, -1.1, 4.4, -0.8}};
    auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
    msg->header.stamp = stampAt(t);
    msg->header.frame_id = "laser";
    msg->angle_min = rf2o_test::kAngleMin;
    msg->angle_increment = rf2o_test::kAngleIncrement;
    msg->angle_max = rf2o_test::kAngleMax;
    msg->range_min = 0.1;
    msg->range_max = 12;
    const double hx = x + 0.22 * std::cos(head), hy = -2.0 + 0.22 * std::sin(head);
    uint32_t seed = static_cast<uint32_t>(std::lround(t * 1000)) + 1;
    for (int j = 0; j < 720; ++j)
    {
      const double a = msg->angle_min + j * msg->angle_increment + head;
      const double c = std::cos(a), s = std::sin(a);
      double r = std::numeric_limits<double>::infinity();
      const auto hit = [&](double d, double other, double lo, double hi) {
          if (d > 0.0 && other >= lo && other <= hi) r = std::min(r, d);
        };
      const auto box = [&](double x0, double y0, double x1, double y1) {
          for (double wall : {x0, x1}) hit((wall - hx) / c, hy + (wall - hx) / c * s, y0, y1);
          for (double wall : {y0, y1}) hit((wall - hy) / s, hx + (wall - hy) / s * c, x0, x1);
        };
      box(-6.3, -4.1, 6.3, 4.1);
      for (const auto & b : boxes) box(b[0], b[1], b[2], b[3]);
      seed = seed * 1664525u + 1013904223u;
      msg->ranges.push_back(r + 0.005 * (2.0 * (seed >> 8) / static_cast<double>(1u << 24) - 1.0));
    }
    if (blank) msg->ranges.assign(720, std::numeric_limits<float>::infinity());
    node->LaserCallBack(msg);
  }

  // 90 Hz odometry with the head TF, as from the MCB, and 10 Hz scans. Returns every
  // stamp, x, y; error is the last one's distance from the truth.
  std::vector<double> drive(const Drive & d, bool reject, double * error = nullptr)
  {
    SetUp();
    referencesOn();
    if (!reject) node->reject_odom_steps = false;  // On by default.
    std::multimap<double, std::function<void()>> events;
    for (int k = 0; k <= std::lround(d.end * 90); ++k)
    {
      const double t = k / 90.0;
      if (!d.silent(t))
      {
        const double raw = d.raw ? d.raw(t) : d.x(t);
        events.emplace(t + d.delay(t), [=, &d] {
            auto msg = std::make_shared<nav_msgs::msg::Odometry>();
            msg->header.stamp = stampAt(1.0 + t);
            msg->pose.pose.position.x = raw;
            msg->pose.pose.orientation.w = 1.0;
            msg->twist.twist.linear.x = d.v(t);
            node->initPoseCallBack(msg);
            node->odomPriorCallBack(msg);
            tfAt(1.0 + t, d.head(t));
            node->drainPendingScans();
          });
      }
      if (k % 9 == 4)
        events.emplace(t + 0.004, [=, &d] {
            fieldScan(1.004 + t, d.x(t + 0.004), (d.scan_head ? d.scan_head : d.head)(t + 0.004));
          });
    }
    std::vector<double> poses;
    rclcpp::Time last(int64_t{0}, RCL_ROS_TIME);
    const double origin = d.raw ? d.raw(0.0) - d.x(0.0) : 0.0;
    for (const auto & event : events)
    {
      event.second();
      if (!node->rf2o_ref.is_initialized() || node->rf2o_ref.last_odom_time == last)
        continue;
      last = node->rf2o_ref.last_odom_time;
      const auto xy = node->rf2o_ref.published_robot_pose_.translation();
      poses.insert(poses.end(), {last.seconds(), xy.x(), xy.y()});
      if (error)
        *error = std::hypot(xy.x() - origin - d.x(last.seconds() - 1.0), xy.y());
    }
    return poses;
  }

  uint64_t steps() {return node->warnings.events["odom_step"].count;}
};

// Raw odometry `from` m from its origin restarts at zero after `silence` s.
Drive reboot(double speed, double from, double silence)
{
  Drive d;
  const double stop = speed > 0.0 ? 1.0 : 3.0, back = std::ceil((stop + silence) * 90) / 90;
  d.end = back + 1.5;
  d.x = [=](double t) {return -4.0 + speed * t;};
  d.v = [=](double) {return speed;};
  d.silent = [=](double t) {return t > stop && t < back - 1e-9;};
  d.raw = [=](double t) {
      return t < back - 1e-9 ? from + speed * (t - stop) : speed * (t - back);
    };
  return d;
}

TEST_F(OdomReset, ParkedRebootHoldsThePose)
{
  double worst_before = 0.0;
  for (double from : {2.0, 5.0, -5.0})
    for (double silence : {0.02, 0.3, 1.5, 3.5})
    {
      double before = 0.0, after = 0.0;
      drive(reboot(0.0, from, silence), false, &before);
      drive(reboot(0.0, from, silence), true, &after);
      EXPECT_EQ(steps(), 1u) << from << " " << silence;
      EXPECT_LT(after, 0.01) << from << " " << silence;
      std::printf("parked from %4.1f m silent %.2f s: error off %.3f on %.3f m\n",
        from, silence, before, after);
      worst_before = std::max(worst_before, before);
    }
  EXPECT_GT(worst_before, 1.0);  // The stream does reproduce the fault.
}

TEST_F(OdomReset, MovingRebootLosesOnlyTheUnseenMotion)
{
  double worst_before = 0.0;
  const auto compare = [&](double speed, double from, double silence) {
      double before = 0.0, after = 0.0;
      drive(reboot(speed, from, silence), false, &before);
      drive(reboot(speed, from, silence), true, &after);
      EXPECT_EQ(steps(), 1u) << speed << " " << from << " " << silence;
      // The last 1 s of scans waits for odometry; older ones ran out of head TF.
      EXPECT_LT(after, speed * std::max(0.0, silence - 1.0) + 0.05)
        << speed << " " << from << " " << silence;
      std::printf("%.0f m/s from %4.1f m silent %.2f s: error off %.3f on %.3f m\n",
        speed, from, silence, before, after);
      worst_before = std::max(worst_before, before);
    };
  for (double from : {4.0, 5.0, 6.0})
    for (double silence : {0.02, 0.3, 1.0, 1.5})
      compare(2.0, from, silence);
  for (double from : {2.0, 5.0})
    compare(1.0, from, 3.5);
  EXPECT_GT(worst_before, 3.0);  // The stream does reproduce the fault.
}

TEST_F(OdomReset, OrdinaryStreamsAreUnchanged)
{
  std::map<std::string, Drive> drives;
  drives["parked"];
  Drive & fast = drives["accelerating to 5.25 m/s through raw zero"];
  // 6 m/s^2 to 5.25 m/s and back, crossing zero at speed.
  fast.x = [](double t) {return -4.0 * std::cos(1.3125 * t);};
  fast.v = [](double t) {return std::abs(5.25 * std::sin(1.3125 * t));};
  Drive & held = drives["pods refreshed every 260 ms"] = fast;
  held.raw = [x = fast.x](double t) {return x(std::floor(t / 0.26) * 0.26);};
  held.v = [v = fast.v](double t) {return v(std::floor(t / 0.26) * 0.26);};
  Drive & stale = drives["pods 500 ms old"] = fast;
  stale.raw = [x = fast.x](double t) {return x(std::floor(t / 0.5) * 0.5);};
  stale.v = [v = fast.v](double t) {return v(std::floor(t / 0.5) * 0.5);};
  Drive & gaps = drives["0.45 s gaps"] = fast;
  gaps.silent = [](double t) {return std::fmod(t, 1.0) > 0.5 && std::fmod(t, 1.0) < 0.95;};
  Drive & late = drives["late and reordered messages"] = fast;
  late.delay = [](double t) {
      const int k = std::lround(t * 90);
      return k % 7 == 3 ? 0.03 : k % 50 > 40 ? 0.2 : 0.0;
    };
  Drive & spin = drives["head turning at 12 rad/s"] = fast;
  spin.x = [](double t) {return -3.0 + 0.5 * t;};
  spin.v = [](double) {return 0.5;};
  spin.head = [](double t) {return 12.0 * t;};
  Drive & outage = drives["1.5 s outage, same origin"] = fast;
  outage.x = [](double t) {return -5.0 + 2.0 * t;};
  outage.v = [](double) {return 2.0;};
  outage.silent = [](double t) {return t > 0.7 && t < 2.2;};

  // A parked robot hit at 3 m/s slides 0.5 m; the pods see it 260 ms late.
  const auto slide = [](double t) {
      const double u = std::clamp(t - 1.0, 0.0, 3.0 / 8.83);
      return 3.0 * u - 8.83 * u * u / 2.0;
    };
  Drive & shove = drives["shoved while parked"];
  shove.x = slide;
  shove.raw = [=](double t) {return slide(std::floor(t / 0.26) * 0.26);};
  shove.v = [](double t) {
      const double u = std::floor(t / 0.26) * 0.26 - 1.0;
      return u < 0.0 ? 0.0 : std::max(0.0, 3.0 - 8.83 * u);
    };
  Drive & hit = drives["collision reversing 5.25 m/s"];
  hit.end = 2.3;  // stays inside the field
  hit.x = [](double t) {return -4.0 + 5.25 * (t < 1.0 ? t : 2.0 - t);};
  hit.v = [](double) {return 5.25;};
  Drive & slip = drives["odometry reading half the motion"] = fast;
  slip.raw = [x = fast.x](double t) {return 0.5 * x(t);};
  slip.v = [v = fast.v](double t) {return 0.5 * v(t);};
  Drive & wobble = drives["position wobbling with a 12 rad/s chassis spin"];
  wobble.raw = [](double t) {return 0.03 * std::sin(12.0 * t);};
  wobble.v = [](double t) {return std::abs(0.36 * std::cos(12.0 * t));};
  // Sim start stalls /odom about 0.6 s while the robot sits at its boot origin.
  drives["0.8 s stall at sim start"].silent = [](double t) {return t > 0.1 && t < 0.9;};
  Drive & home = drives["back to the boot origin across a 0.45 s gap"];
  home.end = 3.0;
  home.x = [](double t) {return t < 1.0 ? 0.5 * t : std::max(0.0, 0.5 - 2.0 * (t - 1.0));};
  home.v = [](double t) {return t < 1.0 ? 0.5 : t < 1.25 ? 2.0 : 0.0;};
  home.silent = [](double t) {return t > 0.85 && t < 1.3;};

  for (const auto & [name, d] : drives)
  {
    const auto before = drive(d, false);
    const auto after = drive(d, true);
    EXPECT_EQ(steps(), 0u) << name;
    EXPECT_GT(after.size(), 60u) << name;
    EXPECT_EQ(before, after) << name;  // Bit for bit.
  }
}

TEST_F(OdomReset, FrozenPodsCatchingUpAreNotMotion)
{
  // The pods freeze for 2 s at 2 m/s while the scans keep tracking, then jump 4 m.
  Drive d = reboot(2.0, 0.0, 0.0);
  d.end = 4.0;
  d.silent = [](double) {return false;};
  d.raw = [](double t) {return 2.0 * (t > 1.0 && t < 3.0 ? 1.0 : t);};
  drive(d, true);
  EXPECT_EQ(steps(), 1u);
}

TEST_F(OdomReset, PublishesAgainAndSurvivesABlankScan)
{
  const Drive d = reboot(0.0, 3.0, 1.0);
  const auto poses = drive(d, true);
  EXPECT_NEAR(poses[poses.size() - 3], 1.0 + d.end, 0.2);
  EXPECT_TRUE(node->have_matched_prior);
  // Another restart, whose first scan after the gap has no returns.
  const auto pose = node->rf2o_ref.robot_pose_;
  const double t = 1.0 + d.end;
  odom(t + 0.02, 0.4);
  tfAt(t + 2.0);
  fieldScan(t + 1.8, -4.0, 0.0, true);
  odom(t + 2.0, 0.0);
  EXPECT_FALSE(node->rf2o_ref.is_initialized());
  fieldScan(t + 1.9, -4.0, 0.0);
  EXPECT_TRUE(node->rf2o_ref.is_initialized());
  EXPECT_TRUE(node->rf2o_ref.robot_pose_.isApprox(pose, 1e-9));
}

TEST_F(OdomReset, HeadAngleRestartingTooStaysBounded)
{
  // The reported head yaw also restarts, 1.57 rad off, with the head still.
  for (double silence : {0.3, 1.5, 3.5})
  {
    Drive d = reboot(0.0, 5.0, silence);
    const double back = d.end - 1.5;
    d.head = [=](double t) {return t < back - 1e-9 ? 0.0 : 1.57;};
    d.scan_head = [](double) {return 0.0;};
    double before = 0.0, after = 0.0;
    drive(d, false, &before);
    drive(d, true, &after);
    EXPECT_LT(after, 0.10) << silence;
    std::printf("head jump, silent %.1f s: error off %.3f on %.3f m\n", silence, before, after);
  }
}
}  // namespace
