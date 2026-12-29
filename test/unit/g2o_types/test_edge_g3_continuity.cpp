#include <gtest/gtest.h>

#include <Eigen/Core>

#include "nav2_teb_controller/g2o_types/edge_g3_continuity.h"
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
  return p;
}

}  // namespace

TEST(EdgeG3Continuity, StraightLineZeroError) {
  auto params = makeParams();

  VertexPose *p0 = new VertexPose();
  p0->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(1, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(2, 0, 0));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);

  EdgeG3Continuity edge;
  edge.setVertex(0, p0);
  edge.setVertex(1, p1);
  edge.setVertex(2, p2);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  EXPECT_NEAR(edge.error()[0], 0.0, 1e-9);

  delete p0;
  delete p1;
  delete p2;
  delete dt1;
  delete dt2;
}

TEST(EdgeG3Continuity, DegeneratePosesZeroError) {
  auto params = makeParams();

  VertexPose *p0 = new VertexPose();
  p0->setEstimate(PoseSE2(1, 1, 0.3));
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(1, 1, 0.3));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(1, 1, 0.3));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);

  EdgeG3Continuity edge;
  edge.setVertex(0, p0);
  edge.setVertex(1, p1);
  edge.setVertex(2, p2);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  // dist < 1e-4 -> early return with zero error
  EXPECT_DOUBLE_EQ(edge.error()[0], 0.0);

  delete p0;
  delete p1;
  delete p2;
  delete dt1;
  delete dt2;
}

TEST(EdgeG3Continuity, ConstantCurvatureZeroError) {
  auto params = makeParams();

  // Same curvature both segments -> steer angles identical -> rate 0 -> no penalty
  VertexPose *p0 = new VertexPose();
  p0->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(1, 0, 0.2));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(2, 0, 0.4));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);

  EdgeG3Continuity edge;
  edge.setVertex(0, p0);
  edge.setVertex(1, p1);
  edge.setVertex(2, p2);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  EXPECT_NEAR(edge.error()[0], 0.0, 1e-9);

  delete p0;
  delete p1;
  delete p2;
  delete dt1;
  delete dt2;
}

TEST(EdgeG3Continuity, HighSteeringRatePenalized) {
  auto params = makeParams();

  // Segment 1: delta_theta=0.6 over 1m  -> phi1 = atan(0.6*1.055)        ≈ 0.56397
  // Segment 2: delta_theta=0.4 over 2.236m -> phi2 = atan(0.4/2.236*1.055) ≈ 0.18656
  // steer_rate = |phi2 - phi1| / avg_dt ≈ 0.37741 > 0.25 - eps -> penalized
  VertexPose *p0 = new VertexPose();
  p0->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(1, 0, 0.6));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(3, 1, 1.0));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);

  EdgeG3Continuity edge;
  edge.setVertex(0, p0);
  edge.setVertex(1, p1);
  edge.setVertex(2, p2);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  // penaltyBoundFromBelow(steering_rate_max=0.25, steer_rate, eps=0.1):
  // 0.25 >= rate + 0.1 ? 0 : (rate + 0.1 - 0.25)
  const double phi1 = std::atan(0.6 * 1.055);
  const double phi2 = std::atan(0.4 / std::sqrt(2.0 * 2.0 + 1.0) * 1.055);
  const double steer_rate = std::abs(phi2 - phi1);
  const double expected = (0.25 >= steer_rate + 0.1) ? 0.0 : steer_rate + 0.1 - 0.25;
  EXPECT_NEAR(edge.error()[0], expected, 1e-6);

  delete p0;
  delete p1;
  delete p2;
  delete dt1;
  delete dt2;
}

TEST(EdgeG3Continuity, UnwrapSteeringAngle) {
  // Steering angle is not pi-periodic: unwrap only picks the equivalent angle
  // modulo 2*pi that is closest to the reference (E13).
  EXPECT_DOUBLE_EQ(EdgeG3Continuity::unwrapSteeringAngle(0.7, 0.5), 0.7);
  EXPECT_DOUBLE_EQ(EdgeG3Continuity::unwrapSteeringAngle(-2.5, 0.5), -2.5);
  EXPECT_DOUBLE_EQ(EdgeG3Continuity::unwrapSteeringAngle(-0.5, 0.5), -0.5);

  // The delta must stay within (-pi, pi]; the old phi +- pi candidates could
  // push it past pi depending on floating-point noise.
  const double r = EdgeG3Continuity::unwrapSteeringAngle(2.8, 0.5);
  EXPECT_NEAR(r, 2.8, 1e-12);

  // E13 regression: phi1 ~ -1.505, phi2 ~ 1.06 (both near +-pi/2). The old
  // tie-break could return phi2 + pi and produce a delta of 5.71 instead of
  // the correct 2.565.
  const double delta = EdgeG3Continuity::unwrapSteeringAngle(1.06, -1.505) - (-1.505);
  EXPECT_NEAR(delta, 2.565, 1e-6);
  EXPECT_LT(std::abs(delta), M_PI);
}

// E13: Jacobian near rotate-in-place (mm-scale translation while turning gives
// steering angles close to +-pi/2, where the old unwrap tie-break flipped the
// branch between computeError() and linearizeOplus()).
TEST(EdgeG3Continuity, JacobianMatchesNumericNearRotateInPlace) {
  auto params = makeParams();

  // phi1 = atan(-13.9) ~ -1.505, phi2 = atan(1.784) ~ 1.060.
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(0.01, 0, -0.13175));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(0.02, 0, -0.13175 + 0.01691));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);

  EdgeG3Continuity edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, p3);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  // delta_phi = 2.565, steer_rate = 2.565 -> active penalty.
  EXPECT_GT(edge.error()[0], 0.0);
  expectAnalyticJacobianMatchesNumericMulti(edge);

  delete p1;
  delete p2;
  delete p3;
  delete dt1;
  delete dt2;
}

// Analytic Jacobian vs finite differences. Curvatures 0.2 and 0.3 ->
// steering rate 0.1986, active (below steering_rate_max + eps); directions
// positive (stable sign branches), angles far from wrap boundaries.
TEST(EdgeG3Continuity, JacobianMatchesNumeric) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(0.5, 0.05, 0.1));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(1.0, 0.15, 0.25));
  VertexTimeDiff *dt1 = new VertexTimeDiff(0.5);
  VertexTimeDiff *dt2 = new VertexTimeDiff(0.5);

  EdgeG3Continuity edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, p3);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  expectAnalyticJacobianMatchesNumericMulti(edge);

  delete p1;
  delete p2;
  delete p3;
  delete dt1;
  delete dt2;
}
int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
