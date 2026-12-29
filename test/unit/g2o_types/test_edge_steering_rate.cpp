#include <gtest/gtest.h>
#include <memory>
#include <array>

#include <Eigen/Core>
#include <cmath>

#include "nav2_teb_controller/g2o_types/edge_steering_rate.h"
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

TEST(EdgeSteeringRate, StraightLineZeroError) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(1, 0, 0));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(2, 0, 0));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);

  EdgeSteeringRate edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, p3);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  EXPECT_NEAR(edge.error()[0], 0.0, 1e-9);

  delete p1;
  delete p2;
  delete p3;
  delete dt1;
  delete dt2;
}

TEST(EdgeSteeringRate, DegenerateSegmentZeroError) {
  auto params = makeParams();

  // dist2 = 0 -> early return, zero error
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(1, 0, 0.3));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(1, 0, 0.3));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);

  EdgeSteeringRate edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, p3);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  EXPECT_DOUBLE_EQ(edge.error()[0], 0.0);

  delete p1;
  delete p2;
  delete p3;
  delete dt1;
  delete dt2;
}

TEST(EdgeSteeringRate, HighRatePenalized) {
  auto params = makeParams();

  // phi1 = atan(1.055*0.5)       ~ 0.4857
  // phi2 = atan(1.055*0.1/2.01)  ~ 0.0525
  // steer_rate = (phi2 - phi1) ~ -0.4332 < -(0.25 - 0.1)
  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(1, 0, 0.5));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(3, 0.2, 0.6));
  VertexTimeDiff *dt1 = new VertexTimeDiff(1.0);
  VertexTimeDiff *dt2 = new VertexTimeDiff(1.0);

  EdgeSteeringRate edge;
  edge.setVertex(0, p1);
  edge.setVertex(1, p2);
  edge.setVertex(2, p3);
  edge.setVertex(3, dt1);
  edge.setVertex(4, dt2);
  edge.setTebConfig(params);
  edge.computeError();

  const double phi1 = std::atan(1.055 * 0.5);
  const double phi2 = std::atan(1.055 * 0.1 / std::sqrt(4.0 + 0.04));
  const double steer_rate = phi2 - phi1;
  // var < -a+eps branch: error = -var - (a - eps)
  const double expected = -steer_rate - (0.25 - 0.1);
  EXPECT_NEAR(edge.error()[0], expected, 1e-6);

  delete p1;
  delete p2;
  delete p3;
  delete dt1;
  delete dt2;
}


// Analytic Jacobian vs finite differences. Steering rate 0.371 rad/s, active
// (rate < steering_rate_max + eps), sign branches positive and stable.
TEST(EdgeSteeringRate, JacobianMatchesNumeric) {
  auto params = makeParams();

  VertexPose *p1 = new VertexPose();
  p1->setEstimate(PoseSE2(0, 0, 0));
  VertexPose *p2 = new VertexPose();
  p2->setEstimate(PoseSE2(0.5, 0.05, 0.1));
  VertexPose *p3 = new VertexPose();
  p3->setEstimate(PoseSE2(1.0, 0.15, 0.3));
  VertexTimeDiff *dt1 = new VertexTimeDiff(0.5);
  VertexTimeDiff *dt2 = new VertexTimeDiff(0.5);

  EdgeSteeringRate edge;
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
struct RateFixture {
  teb_controller::Params params = makeParams();
  std::unique_ptr<VertexPose> p[3];
  std::unique_ptr<VertexTimeDiff> dt[2];
  EdgeSteeringRate edge;
  RateFixture(const std::array<PoseSE2, 3> &poses, double dt_val) {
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

// Same convention as G3: cusp = ~pi wheel swing; straight reverse across the
// +-pi wrap is free (steering difference is 2*pi-periodic).
TEST(EdgeSteeringRate, CuspPenalizedReverseWrapFree) {
  RateFixture cusp_f(cusp::poses(0.3, 0.2, 1.055, /*keep=*/false), 0.4);
  EXPECT_NEAR(cusp_f.edge.error()[0], (M_PI - 0.6) / 0.4 - (0.25 - 0.1), 1e-9);
  expectAnalyticJacobianMatchesNumericMulti(cusp_f.edge);
  RateFixture wrap(cusp::reverseAcrossWrap(0.2, 0.002), 0.4);
  EXPECT_NEAR(wrap.edge.error()[0], 0.0, 1e-12);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
