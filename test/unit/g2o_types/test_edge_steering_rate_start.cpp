#include <gtest/gtest.h>
#include <memory>
#include <array>

#include <Eigen/Core>
#include <cmath>

#include "nav2_teb_controller/g2o_types/edge_steering_rate_start.h"
#include "nav2_teb_controller/g2o_types/vertex_pose.h"
#include "nav2_teb_controller/g2o_types/vertex_timediff.h"
#include "test_jacobian_utils.hpp"
#include "nav2_teb_controller/math_utils.hpp"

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

TEST(EdgeSteeringRateStart, MatchingInitialAngleZeroError) {
  auto params = makeParams();

  // phi = atan(1.055*0.2) ~ 0.208, measured = 0.2 -> rate ~ 0.008
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(1, 0, 0.2));
  VertexTimeDiff *dt = new VertexTimeDiff(1.0);

  EdgeSteeringRateStart edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, dt);
  edge.setInitialSteeringAngle(0.2);
  edge.setTebConfig(params);
  edge.computeError();

  EXPECT_NEAR(edge.error()[0], 0.0, 1e-9);

  delete p1;
  delete p2;
  delete dt;
}

TEST(EdgeSteeringRateStart, HighInitialRatePenalized) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(1, 0, 0.2));
  VertexTimeDiff *dt = new VertexTimeDiff(1.0);

  EdgeSteeringRateStart edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, dt);
  edge.setInitialSteeringAngle(0.0);
  edge.setTebConfig(params);
  edge.computeError();

  // phi = atan(1.055*0.2) (hard direction sign, no sigmoid scaling - E11)
  const double phi = std::atan(1.055 * 0.2);
  const double expected = phi - (0.25 - 0.1);
  EXPECT_NEAR(edge.error()[0], expected, 1e-6);

  delete p1;
  delete p2;
  delete dt;
}


// Analytic Jacobian vs finite differences. phi ~ 0.398 rad, measured 0.1:
// rate = 0.595, active; |phi - meas| well inside (-pi, pi), forward motion.
TEST(EdgeSteeringRateStart, JacobianMatchesNumeric) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(0.5, 0.05, 0.2));
  VertexTimeDiff *dt = new VertexTimeDiff(0.5);

  EdgeSteeringRateStart edge;
  edge.setInitialSteeringAngle(0.1);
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
// E11: start edge sees the robot's wheel angle convention exactly.
// Limit 0.1 with eps 0.1 -> every non-zero rate is penalised (E14 clamp).
double startError(double s, double dtheta, double measured, bool reverse) {
  auto params = makeParams();
  params.FollowPath.robot.steering_rate_max = 0.1;
  auto v1 = std::make_unique<VertexPose>();
  auto v2 = std::make_unique<VertexPose>();
  auto dt = std::make_unique<VertexTimeDiff>(0.4);
  v1->setEstimate(PoseSE2(0, 0, 0));
  v2->setEstimate(PoseSE2(reverse ? -s : s, 0, dtheta));
  EdgeSteeringRateStart edge;
  edge.setVertex(0, v1.get());
  edge.setVertex(1, v2.get());
  edge.setVertex(2, dt.get());
  edge.setInitialSteeringAngle(measured);
  edge.setTebConfig(params);
  edge.computeError();
  return edge.error()[0];
}
}  // namespace

TEST(EdgeSteeringRateStart, MatchesWheelAngleShortSegments) {
  for (double s : {0.05, 0.1, 0.3}) {
    // forward, wheel at 0.3: dtheta / s = tan(0.3) / L  (fast_sigmoid used to shrink phi)
    const double dtheta = std::tan(0.3) / 1.055 * s;
    EXPECT_NEAR(startError(s, dtheta, 0.3, false), 0.0, 1e-9) << "s=" << s;
    // reverse, wheel at pi - 0.3 driving forward: v < 0, omega > 0 -> dtheta = +tan(0.3)/L * s
    EXPECT_NEAR(startError(s, dtheta, M_PI - 0.3, true), 0.0, 1e-9) << "reverse s=" << s;
  }
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
