#include <gtest/gtest.h>

#include <Eigen/Core>
#include <array>
#include <cmath>
#include <memory>

#include "nav2_teb_controller/g2o_types/edge_steering_angle_goal.h"
#include "nav2_teb_controller/g2o_types/vertex_pose.h"
#include "test_jacobian_utils.hpp"

using namespace nav2_teb_controller;

namespace {

constexpr double kWheelbase = 1.055;
constexpr double kEps = 0.1;
constexpr double kBound = M_PI_2 / 6.0;

teb_controller::Params makeParams() {
  teb_controller::Params p;
  p.FollowPath.robot.wheelbase = kWheelbase;
  p.FollowPath.optimizer.penalty_epsilon = kEps;
  p.FollowPath.optimizer.exact_arc_length = false;
  return p;
}

/// Owns the 5 vertices and the edge under test.
struct Fixture {
  teb_controller::Params params = makeParams();
  std::array<std::unique_ptr<VertexPose>, 5> v;
  EdgeSteeringAngleGoal edge;

  explicit Fixture(const std::array<PoseSE2, 5> &poses) {
    for (int i = 0; i < 5; ++i) {
      v[i] = std::make_unique<VertexPose>();
      v[i]->setEstimate(poses[i]);
      edge.setVertex(i, v[i].get());
    }
    edge.setTebConfig(params);
    edge.computeError();
  }
  double error() const { return edge.error()[0]; }
};

/// 5 poses on a circle of radius r around the origin, start angle a0, step a,
/// headings tangent to the direction of travel (counter-clockwise if a > 0).
/// reverse=true: same geometry, robot drives backwards (heading flipped by pi).
std::array<PoseSE2, 5> arc(double r, double a0, double a, bool reverse = false) {
  std::array<PoseSE2, 5> out;
  for (int i = 0; i < 5; ++i) {
    const double ang = a0 + i * a;
    double heading = ang + (a > 0 ? M_PI_2 : -M_PI_2);
    if (reverse) heading += M_PI;
    out[i] = PoseSE2(r * std::cos(ang), r * std::sin(ang), heading);
  }
  return out;
}

/// Expected error for a constant-curvature window: mean curvature over the
/// 4 chords is 4a / (4 * 2 r sin(a/2)).
double expectedArcError(double r, double a) {
  const double kappa = std::abs(a) / (2.0 * r * std::sin(std::abs(a) / 2.0));
  const double phi = std::atan(kWheelbase * kappa);
  return std::max(phi - (kBound - kEps), 0.0);
}

std::array<PoseSE2, 5> line(double x0, double y0, double heading, double spacing) {
  std::array<PoseSE2, 5> out;
  for (int i = 0; i < 5; ++i)
    out[i] = PoseSE2(x0 + i * spacing * std::cos(heading), y0 + i * spacing * std::sin(heading),
                     heading);
  return out;
}

}  // namespace

// E2: the former circle fit penalised x = 0..4 on y = 0 (R = sqrt(2)).
TEST(EdgeSteeringAngleGoal, StraightLineAxisAlignedZero) {
  for (double spacing : {1.0, 0.25, 0.1}) {
    Fixture f(line(0.0, 0.0, 0.0, spacing));
    EXPECT_NEAR(f.error(), 0.0, 1e-12) << "spacing=" << spacing;
  }
}

// E2: 980/1134 floating-point straight lines in arbitrary directions were penalised.
TEST(EdgeSteeringAngleGoal, StraightLineArbitraryDirectionsZero) {
  for (int k = 0; k < 360; k += 7) {
    const double heading = angles::normalize_angle(k * M_PI / 180.0);
    Fixture f(line(1.234, -5.678, heading, 0.1));
    EXPECT_NEAR(f.error(), 0.0, 1e-12) << "heading=" << heading;
  }
}

TEST(EdgeSteeringAngleGoal, WideArcZeroError) {
  // R = 10 -> phi ~ 0.105 < bound - eps
  Fixture f(arc(10.0, 0.0, 10.0 * M_PI / 180.0));
  EXPECT_NEAR(f.error(), 0.0, 1e-12);
}

TEST(EdgeSteeringAngleGoal, TightCirclePenalized) {
  const double a = 18.0 * M_PI / 180.0;
  Fixture f(arc(1.0, 0.0, a));
  EXPECT_NEAR(f.error(), expectedArcError(1.0, a), 1e-9);
  EXPECT_GT(f.error(), 0.5);
}

TEST(EdgeSteeringAngleGoal, ClockwiseSameMagnitude) {
  const double a = 18.0 * M_PI / 180.0;
  Fixture ccw(arc(1.0, 0.0, a));
  Fixture cw(arc(1.0, 0.0, -a));
  EXPECT_NEAR(cw.error(), ccw.error(), 1e-9);
}

TEST(EdgeSteeringAngleGoal, ReverseSameAsForward) {
  const double a = 18.0 * M_PI / 180.0;
  Fixture fwd(arc(1.0, 0.3, a));
  Fixture rev(arc(1.0, 0.3, a, /*reverse=*/true));
  EXPECT_NEAR(rev.error(), fwd.error(), 1e-9);
}

// Headings crossing +-pi inside the window must not produce a 2*pi jump.
TEST(EdgeSteeringAngleGoal, HeadingAcrossPiNoJump) {
  const double a = 5.0 * M_PI / 180.0;
  // tangent heading = a0 + i*a + pi/2 crosses pi around i = 2
  Fixture f(arc(5.0, M_PI_2 - 2.0 * a, a));
  EXPECT_NEAR(f.error(), expectedArcError(5.0, a), 1e-9);
}

TEST(EdgeSteeringAngleGoal, RotateInPlaceZero) {
  std::array<PoseSE2, 5> poses;
  for (int i = 0; i < 5; ++i) poses[i] = PoseSE2(1.0, 2.0, 0.3 * i);
  Fixture f(poses);
  EXPECT_DOUBLE_EQ(f.error(), 0.0);
}

// Analytic Jacobian vs finite differences on an active (penalised) arc.
TEST(EdgeSteeringAngleGoal, JacobianMatchesNumeric) {
  Fixture f(arc(2.0, 0.0, 18.0 * M_PI / 180.0));
  ASSERT_GT(f.error(), 0.0);
  expectAnalyticJacobianMatchesNumericMulti(f.edge);
}

// E7: the circle-fit Jacobian was only exact for points exactly on a circle.
// Off-circle points (radial noise) and a window crossing +-pi.
TEST(EdgeSteeringAngleGoal, JacobianMatchesNumericNoisyAndAcrossPi) {
  auto noisy = arc(1.0, 0.0, 18.0 * M_PI / 180.0);
  const double noise[5] = {0.02, -0.02, 0.015, -0.01, 0.02};
  for (int i = 0; i < 5; ++i) {
    const double ang = i * 18.0 * M_PI / 180.0;
    noisy[i] = PoseSE2(noisy[i].x() + noise[i] * std::cos(ang),
                       noisy[i].y() + noise[i] * std::sin(ang), noisy[i].theta() + noise[i]);
  }
  Fixture f1(noisy);
  ASSERT_GT(f1.error(), 0.0);
  expectAnalyticJacobianMatchesNumericMulti(f1.edge);

  const double a = 12.0 * M_PI / 180.0;
  Fixture f2(arc(1.5, M_PI_2 - 2.0 * a, a));
  ASSERT_GT(f2.error(), 0.0);
  expectAnalyticJacobianMatchesNumericMulti(f2.edge);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
