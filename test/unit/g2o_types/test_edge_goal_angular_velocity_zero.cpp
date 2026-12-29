#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <vector>

#include "nav2_teb_controller/g2o_types/edge_goal_angular_velocity_zero.h"
#include "nav2_teb_controller/g2o_types/vertex_pose.h"
#include "nav2_teb_controller/g2o_types/vertex_timediff.h"
#include "test_jacobian_utils.hpp"

using namespace nav2_teb_controller;

namespace {

teb_controller::Params makeParams() {
  teb_controller::Params p;
  p.FollowPath.robot.wheelbase = 1.055;
  p.FollowPath.optimizer.penalty_epsilon = 0.1;
  p.FollowPath.optimizer.exact_arc_length = false;
  return p;
}

}  // namespace

TEST(EdgeGoalAngularVelocityZero, StandingStillZeroError) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p4 = new VertexPose();
  p4->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p5 = new VertexPose();
  p5->setEstimate(PoseSE2(0, 0, 0));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt3 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt4 = new VertexTimeDiff(1.0);

  EdgeGoalAngularVelocityZero edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, p3);
  edge.setVertex(3, p4);
  edge.setVertex(4, p5);
  edge.setVertex(5, dt1);
  edge.setVertex(6, dt2);
  edge.setVertex(7, dt3);
  edge.setVertex(8, dt4);
  edge.setTebConfig(params);
  edge.computeError();

  EXPECT_DOUBLE_EQ(edge.error()[0], 0.0);  // v ~ 0 -> early return

  delete p1;
  delete p2;
  delete p3;
  delete p4;
  delete p5;
  delete dt1;
  delete dt2;
  delete dt3;
  delete dt4;
}

TEST(EdgeGoalAngularVelocityZero, RotatingTrajectoryPenalized) {
  auto params = makeParams();

  // theta profile 0, 0.5, 1.0, 1.5, 2.0 with dt = 1. The corrected unwrap
  // (theta[i+1] = theta[i] + normalize(theta[i+1] - theta[i])) recovers this
  // profile exactly, so the regression slope is 0.5.
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0.0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(1, 0, 0.5));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(2, 0, 1.0));
  VertexPose *p4 = new VertexPose();
  p4->setEstimate(PoseSE2(3, 0, 1.5));
  VertexPose *p5 = new VertexPose();
  p5->setEstimate(PoseSE2(4, 0, 2.0));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt3 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt4 = new VertexTimeDiff(1.0);

  EdgeGoalAngularVelocityZero edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, p3);
  edge.setVertex(3, p4);
  edge.setVertex(4, p5);
  edge.setVertex(5, dt1);
  edge.setVertex(6, dt2);
  edge.setVertex(7, dt3);
  edge.setVertex(8, dt4);
  edge.setTebConfig(params);
  edge.computeError();

  const double omega = 0.5;
  const double v = 4.0 / 4.0;
  // steering angle = atan2(omega * L, v) = atan2(0.5275, 1) ~ 0.4855 rad
  EXPECT_NEAR(edge.error()[0], std::atan2(omega * 1.055, v), 1e-9);
  EXPECT_NEAR(edge.error()[0], 0.4855, 1e-3);

  delete p1;
  delete p2;
  delete p3;
  delete p4;
  delete p5;
  delete dt1;
  delete dt2;
  delete dt3;
  delete dt4;
}


// Analytic Jacobian vs finite differences. Gentle arc: v ~ 0.92 m/s (above the
// 1e-4 guard), non-trivial omega from the LSQ slope; all normalize_angle()
// arguments of the theta recursion are >= 0.15 rad away from +/-pi.
TEST(EdgeGoalAngularVelocityZero, JacobianMatchesNumeric) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0.0, 0.0, 1.0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(0.8, 0.1, 1.2));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(1.6, 0.4, 1.4));
  VertexPose *p4 = new VertexPose();
  p4->setEstimate(PoseSE2(2.4, 0.9, 1.6));
  VertexPose *p5 = new VertexPose();
  p5->setEstimate(PoseSE2(3.2, 1.6, 1.8));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt3 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt4 = new VertexTimeDiff(1.0);

  EdgeGoalAngularVelocityZero edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, p3);
  edge.setVertex(3, p4);
  edge.setVertex(4, p5);
  edge.setVertex(5, dt1);
  edge.setVertex(6, dt2);
  edge.setVertex(7, dt3);
  edge.setVertex(8, dt4);
  edge.setTebConfig(params);
  edge.computeError();

  expectAnalyticJacobianMatchesNumericMulti(edge);

  delete p1;
  delete p2;
  delete p3;
  delete p4;
  delete p5;
  delete dt1;
  delete dt2;
  delete dt3;
  delete dt4;
}
int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
