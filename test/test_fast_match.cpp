// max_good_speed: a match over max_speed counts only if it grades good.
#include "startup_fixture.hpp"

namespace rf2o_test
{
class FastMatch : public Startup
{
protected:
  // Parked, then shoved 0.4 m within one 50 ms scan (8 m/s) that the wheels miss.
  double shovedX(double max_good_speed, double min_valid_fraction = 0.5)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"init_pose_from_topic", "/odom"}, {"odom_prior_topic", "/odom"},
        {"fixed_heading", true}, {"confidence_enabled", true},
        {"max_speed", 6.0}, {"max_good_speed", max_good_speed},
        {"min_valid_fraction", min_valid_fraction}});
    node = std::make_unique<rf2o::CLaserOdometry2DNode>(options);
    for (int i = 0; i < 10; ++i) scene(1.0 + i * 0.05);
    scene(1.5, 0.4);
    return node->rf2o_ref.robot_pose_.translation().x();
  }
};

TEST_F(FastMatch, OffByDefault)
{
  EXPECT_DOUBLE_EQ(node->max_good_speed, 0.0);
  EXPECT_NEAR(shovedX(0.0), 0.0, 0.02);
}

TEST_F(FastMatch, GoodMatchIsKept) {EXPECT_NEAR(shovedX(12.0), 0.4, 0.03);}

TEST_F(FastMatch, DegradedMatchIsRejected) {EXPECT_NEAR(shovedX(12.0, 1.1), 0.0, 0.02);}

TEST_F(FastMatch, TooFastIsRejected) {EXPECT_NEAR(shovedX(7.0), 0.0, 0.02);}
}  // namespace rf2o_test
