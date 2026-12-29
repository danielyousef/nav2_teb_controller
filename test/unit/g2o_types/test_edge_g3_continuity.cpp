#include <gtest/gtest.h>
#include <memory>
#include <cmath>
#include <array>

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
  p.FollowPath.optimizer.exact_arc_length = false;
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
namespace cusp {
// Segment 1 forward over s with wheel angle phi; segment 2 reverses over s.
// keep=true : body keeps turning the same way relative to travel (dtheta2 = -k s),
//             for the 360 deg wheel that is phi2 = phi - pi (a ~pi wheel swing).
// keep=false: dtheta2 = +k s -> phi2 = pi - phi.
inline std::array<PoseSE2, 3> poses(double phi, double s, double L, bool keep) {
  const double k = std::tan(phi) / L;
  const double th1 = k * s;
  const PoseSE2 p0(0.0, 0.0, 0.0);
  const PoseSE2 p1(s, 0.0, th1);
  const double th2 = keep ? th1 - k * s : th1 + k * s;
  const PoseSE2 p2(s - s * std::cos(th1), -s * std::sin(th1), th2);
  return {p0, p1, p2};
}
// Straight reverse (heading 0, driving -x) with tiny opposite turns, so the
// wheel angle crosses +-pi between the two segments.
inline std::array<PoseSE2, 3> reverseAcrossWrap(double s, double dth) {
  const PoseSE2 p0(0.0, 0.0, 0.0);
  const PoseSE2 p1(-s, 0.0, dth);
  const PoseSE2 p2(-s - s * std::cos(dth), -s * std::sin(dth), 0.0);
  return {p0, p1, p2};
}
}  // namespace cusp

namespace {
struct G3Fixture {
  teb_controller::Params params = makeParams();
  std::unique_ptr<VertexPose> p[3];
  std::unique_ptr<VertexTimeDiff> dt[2];
  EdgeG3Continuity edge;
  G3Fixture(const std::array<PoseSE2, 3> &poses, double dt_val, bool exact = false) {
    params.FollowPath.optimizer.exact_arc_length = exact;
    for (int i = 0; i < 3; ++i) {
      p[i] = std::make_unique<VertexPose>();
      p[i]->setEstimate(poses[i]);
      edge.setVertex(i, p[i].get());
    }
    for (int i = 0; i < 2; ++i) {
      dt[i] = std::make_unique<VertexTimeDiff>(dt_val);
      edge.setVertex(3 + i, dt[i].get());
    }
    edge.setTebConfig(params);
    edge.computeError();
  }
};
}  // namespace

// E8 (360 deg tricycle): a forward->reverse cusp needs the wheel to swing ~pi.
// The former atan(-kappa L) mapped reverse segments into (-pi/2, pi/2).
TEST(EdgeG3Continuity, CuspIsWheelSwingPenalized) {
  for (bool exact : {false, true}) {
    G3Fixture keep(cusp::poses(0.3, 0.2, 1.055, /*keep=*/true), 0.4, exact);
    EXPECT_NEAR(keep.edge.error()[0], M_PI / 0.4 + 0.1 - 0.25, 1e-9) << "exact=" << exact;
  }
  G3Fixture other(cusp::poses(0.3, 0.2, 1.055, /*keep=*/false), 0.4);
  EXPECT_NEAR(other.edge.error()[0], (M_PI - 0.6) / 0.4 + 0.1 - 0.25, 1e-9);
}

// Straight reverse: wheel at ~+-pi on both segments; the wrap must not count.
TEST(EdgeG3Continuity, ReverseStraightAcrossWrapZero) {
  G3Fixture f(cusp::reverseAcrossWrap(0.2, 0.002), 0.4);
  EXPECT_NEAR(f.edge.error()[0], 0.0, 1e-12);
}

// Reverse driving on a constant arc: wheel angle constant (> pi/2) -> no penalty.
TEST(EdgeG3Continuity, ReverseConstantCurvatureZero) {
  const double k = 0.5, s = 0.2;
  const std::array<PoseSE2, 3> poses = {PoseSE2(0, 0, 0), PoseSE2(-s, 0, -k * s),
                                        PoseSE2(-s - s * std::cos(-k * s), -s * std::sin(-k * s), -2 * k * s)};
  G3Fixture f(poses, 0.4);
  EXPECT_NEAR(f.edge.error()[0], 0.0, 1e-9);
}

TEST(EdgeG3Continuity, JacobianMatchesNumericReverseAndCusp) {
  G3Fixture cusp_f(cusp::poses(0.3, 0.2, 1.055, /*keep=*/false), 0.4);
  ASSERT_GT(cusp_f.edge.error()[0], 0.0);
  expectAnalyticJacobianMatchesNumericMulti(cusp_f.edge);
  for (bool exact : {false, true}) {
    // two reverse segments with different curvature, rate active
    const std::array<PoseSE2, 3> poses = {PoseSE2(0, 0, 0.1), PoseSE2(-0.3, -0.03, -0.2),
                                          PoseSE2(-0.55, 0.05, 0.3)};
    G3Fixture f(poses, 0.3, exact);
    ASSERT_GT(f.edge.error()[0], 0.0);
    expectAnalyticJacobianMatchesNumericMulti(f.edge);
  }
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
