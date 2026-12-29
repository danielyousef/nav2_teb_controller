#include <gtest/gtest.h>
#include <memory>
#include <cmath>
#include <array>

#include <Eigen/Core>

#include "nav2_teb_controller/g2o_types/edge_steering_rate_goal.h"
#include "nav2_teb_controller/g2o_types/vertex_pose.h"
#include "nav2_teb_controller/g2o_types/vertex_timediff.h"
#include "test_jacobian_utils.hpp"

using namespace nav2_teb_controller;

namespace {

teb_controller::Params makeParams() {
  teb_controller::Params p;
  p.FollowPath.robot.wheelbase = 1.055;
  p.FollowPath.robot.steering_rate_max = 0.25;
  p.FollowPath.optimizer.penalty_epsilon = 0.1;
  p.FollowPath.optimizer.exact_arc_length = false;
  return p;
}

}  // namespace

TEST(EdgeSteeringRateGoal, MatchingGoalAngleZeroError) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(1, 0, 0.2));
  VertexTimeDiff *dt = new VertexTimeDiff(1.0);

  EdgeSteeringRateGoal edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, dt);
  edge.setGoalSteeringAngle(0.2);
  edge.setTebConfig(params);
  edge.computeError();

  EXPECT_NEAR(edge.error()[0], 0.0, 1e-9);

  delete p1;
  delete p2;
  delete dt;
}


// Analytic Jacobian vs finite differences. phi ~ 0.398 rad, goal 0.5:
// rate = 0.205, active; forward motion (direction sign +1).
TEST(EdgeSteeringRateGoal, JacobianMatchesNumeric) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(0.5, 0.05, 0.2));
  VertexTimeDiff *dt = new VertexTimeDiff(0.5);

  EdgeSteeringRateGoal edge;
  edge.setGoalSteeringAngle(0.5);
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, dt);
  edge.setTebConfig(params);
  edge.computeError();

  expectAnalyticJacobianMatchesNumericMulti(edge);

  delete p1;
  delete p2;
  delete dt;
}
namespace {
double goalError(double s, double dtheta, bool reverse) {
  auto params = makeParams();
  auto v1 = std::make_unique<VertexPose>();
  auto v2 = std::make_unique<VertexPose>();
  auto dt = std::make_unique<VertexTimeDiff>(0.4);
  v1->setEstimate(PoseSE2(0, 0, 0));
  v2->setEstimate(PoseSE2(reverse ? -s : s, 0, dtheta));
  EdgeSteeringRateGoal edge;
  edge.setVertex(0, v1.get());
  edge.setVertex(1, v2.get());
  edge.setVertex(2, dt.get());
  edge.setTebConfig(params);
  edge.computeError();
  return edge.error()[0];
}
}  // namespace

// E11: exact phi (no sigmoid shrink). Reverse into the goal means the wheel
// points backwards (|phi| > pi/2), far from the goal wheel angle 0.
TEST(EdgeSteeringRateGoal, ExactMagnitudeAndReverseWheelAngle) {
  const double s = 0.1, dtheta = 0.05;
  const double phi_fwd = std::atan(1.055 * dtheta / s);
  EXPECT_NEAR(goalError(s, dtheta, false), phi_fwd / 0.4 - (0.25 - 0.1), 1e-9);
  const double phi_rev = std::atan2(1.055 * -dtheta, -s);
  EXPECT_NEAR(goalError(s, -dtheta, true), std::abs(phi_rev) / 0.4 - (0.25 - 0.1), 1e-9);
  EXPECT_GT(std::abs(phi_rev), M_PI_2);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
