#include <gtest/gtest.h>

#include <cmath>

#include "nav2_teb_controller/g2o_types/penalties.h"

using namespace nav2_teb_controller;

namespace {
constexpr double kEps = 0.1;
}  // namespace

// Regular case (a >= epsilon): unchanged semantics, dead zone |var| <= a - eps.
TEST(Penalties, SymmetricIntervalRegular) {
  EXPECT_DOUBLE_EQ(penaltyBoundToInterval(0.0, 1.0, kEps), 0.0);
  EXPECT_DOUBLE_EQ(penaltyBoundToInterval(0.9, 1.0, kEps), 0.0);
  EXPECT_NEAR(penaltyBoundToInterval(1.2, 1.0, kEps), 0.3, 1e-12);
  EXPECT_NEAR(penaltyBoundToInterval(-1.2, 1.0, kEps), 0.3, 1e-12);
  EXPECT_DOUBLE_EQ(penaltyBoundToIntervalDerivative(1.2, 1.0, kEps), 1.0);
  EXPECT_DOUBLE_EQ(penaltyBoundToIntervalDerivative(-1.2, 1.0, kEps), -1.0);
  EXPECT_DOUBLE_EQ(penaltyBoundToIntervalDerivative(0.5, 1.0, kEps), 0.0);
}

// E14: a < epsilon used to invert the interval (penalty never 0, jump 1e-4 -> 0.2
// at var = eps, minimum at +eps). Now the bound clamps to 0: penalty = |var|.
TEST(Penalties, SymmetricIntervalLimitBelowEpsilon) {
  for (double a : {0.0, 0.05}) {
    EXPECT_DOUBLE_EQ(penaltyBoundToInterval(0.0, a, kEps), 0.0) << "a=" << a;
    // continuous around var = eps (old code jumped here)
    const double below = penaltyBoundToInterval(kEps - 1e-9, a, kEps);
    const double above = penaltyBoundToInterval(kEps + 1e-9, a, kEps);
    EXPECT_NEAR(below, above, 1e-8) << "a=" << a;
    // symmetric and non-negative
    for (double v : {-0.3, -0.1, -0.01, 0.01, 0.1, 0.3}) {
      EXPECT_GE(penaltyBoundToInterval(v, a, kEps), 0.0);
      EXPECT_NEAR(penaltyBoundToInterval(v, a, kEps), penaltyBoundToInterval(-v, a, kEps), 1e-12);
      EXPECT_NEAR(penaltyBoundToInterval(v, a, kEps), std::abs(v), 1e-12);
      EXPECT_DOUBLE_EQ(penaltyBoundToIntervalDerivative(v, a, kEps), v > 0 ? 1.0 : -1.0);
    }
  }
}

TEST(Penalties, AsymmetricIntervalRegular) {
  EXPECT_DOUBLE_EQ(penaltyBoundToInterval(0.0, -1.0, 1.0, kEps), 0.0);
  EXPECT_NEAR(penaltyBoundToInterval(1.2, -1.0, 1.0, kEps), 0.3, 1e-12);
  EXPECT_NEAR(penaltyBoundToInterval(-1.2, -1.0, 1.0, kEps), 0.3, 1e-12);
  EXPECT_DOUBLE_EQ(penaltyBoundToIntervalDerivative(-1.2, -1.0, 1.0, kEps), -1.0);
}

// Interval narrower than 2*eps collapses to its midpoint instead of inverting.
TEST(Penalties, AsymmetricIntervalNarrowerThanTwoEpsilon) {
  const double a = 0.0, b = 0.1, mid = 0.05;
  EXPECT_DOUBLE_EQ(penaltyBoundToInterval(mid, a, b, kEps), 0.0);
  for (double v : {-0.2, 0.0, 0.04, 0.06, 0.2}) {
    EXPECT_GE(penaltyBoundToInterval(v, a, b, kEps), 0.0);
    EXPECT_NEAR(penaltyBoundToInterval(v, a, b, kEps), std::abs(v - mid), 1e-12);
  }
  EXPECT_DOUBLE_EQ(penaltyBoundToIntervalDerivative(0.0, a, b, kEps), -1.0);
  EXPECT_DOUBLE_EQ(penaltyBoundToIntervalDerivative(0.2, a, b, kEps), 1.0);
}

TEST(Penalties, BoundFromBelowUnchanged) {
  EXPECT_DOUBLE_EQ(penaltyBoundFromBelow(1.0, 0.5, kEps), 0.0);
  EXPECT_NEAR(penaltyBoundFromBelow(0.5, 0.5, kEps), 0.1, 1e-12);
  EXPECT_DOUBLE_EQ(penaltyBoundFromBelowDerivative(0.5, 0.5, kEps), -1.0);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
