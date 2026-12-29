// Phase-0 offline closed-loop tests (work plan 08, tier 1). Each scenario runs the controller
// pipeline against a 360 deg tricycle plant with the shipped config
// (config/teb_controller_params.yaml) and checks gross properties: goal reached within the
// Nav2 tolerance, no collision (independent oracle), finite commands, no oscillation.
//
// Metrics of every run are appended to closed_loop_metrics.csv in the test working directory;
// test/integration/closed_loop/baselines/phase0.csv holds the Phase-0 numbers for comparison. Per-tick traces
// go to closed_loop_<scenario>.csv.

#include <gtest/gtest.h>

#include <fstream>
#include <string>
#include <vector>

#include "harness.hpp"

using namespace nav2_teb_controller;
using namespace nav2_teb_controller::closed_loop;

namespace {

teb_controller::Params shippedParams() {
  const std::string yaml = std::string(TEB_SOURCE_DIR) + "/config/teb_controller_params.yaml";
  rclcpp::NodeOptions opts;
  opts.arguments({"--ros-args", "--params-file", yaml, "--log-level", "error"});
  auto node = std::make_shared<rclcpp::Node>("controller_server", opts);
  teb_controller::ParamListener listener(node->get_node_parameters_interface());
  return listener.get_params();
}

// Shipped footprint: circles from x = -1.15 m to +1.65 m, half width ~0.55 m.
std::vector<Scenario> scenarios() {
  std::vector<Scenario> out;

  {  // baseline precision on a straight line
    Scenario s;
    s.name = "straight_4m";
    s.plan = PlanBuilder(0, 0, 0).straight(4.0).path;
    s.timeout = 40;
    out.push_back(s);
  }
  {  // quarter circle R = 3 m, tangent headings
    Scenario s;
    s.name = "curve_r3";
    s.plan = PlanBuilder(0, 0, 0).straight(1.0).arc(3.0, M_PI_2).straight(1.0).path;
    s.timeout = 60;
    out.push_back(s);
  }
  {  // horizon longer than max_global_plan_lookahead_dist (6 m)
    Scenario s;
    s.name = "long_horizon_9m";
    s.plan = PlanBuilder(0, 0, 0).straight(9.0).path;
    s.timeout = 80;
    out.push_back(s);
  }
  {  // corridor (0.25 m free each side) ending at a dock wall 0.3 m in front of the footprint
    Scenario s;
    s.name = "docking_corridor";
    s.plan = PlanBuilder(0, 0, 0).straight(5.0).path;
    const double half_free = 0.55 + 0.25;
    s.obstacles = {{-2.0, half_free, 8.0, half_free + 0.3},           // left wall
                   {-2.0, -half_free - 0.3, 8.0, -half_free},         // right wall
                   {5.0 + 1.65 + 0.3, -1.5, 5.0 + 1.65 + 0.6, 1.5}};  // dock
    s.timeout = 60;
    out.push_back(s);
  }
  {  // 180 deg goal with a Hybrid-A*-like turnaround plan (goal-approach regression, 2026-12-29)
    Scenario s;
    s.name = "turnaround_180";
    s.plan = PlanBuilder(0, 0, 0).straight(3.0).arc(1.6, M_PI).straight(1.0).path;
    s.timeout = 80;
    out.push_back(s);
    // same with the wheel actuator at the configured steering_rate_max (0.25 rad/s)
    s.name = "turnaround_180_wheel025";
    s.steer_rate = 0.25;
    s.timeout = 120;
    out.push_back(s);
  }
  return out;
}

void appendMetrics(const std::string &line) {
  const std::string file = "closed_loop_metrics.csv";
  const bool exists = std::ifstream(file).good();
  std::ofstream out(file, std::ios::app);
  if (!exists)
    out << Metrics::csvHeader() << "\n";
  out << line << "\n";
}

class ClosedLoop : public ::testing::TestWithParam<Scenario> {};

TEST_P(ClosedLoop, ReachesGoalSafely) {
  const Scenario &sc = GetParam();
  const auto params = shippedParams();
  const Metrics m = runScenario(sc, params, "closed_loop_" + sc.name + ".csv");
  appendMetrics(m.csv(sc.name));
  RecordProperty("metrics", m.csv(sc.name));
  std::printf("[ METRICS  ] %s\n", m.csv(sc.name).c_str());

  EXPECT_TRUE(m.finite);
  EXPECT_TRUE(m.reached) << "final xy err " << m.final_xy_err << " m, yaw err " << m.final_yaw_err
                         << " rad after " << m.ticks << " ticks";
  EXPECT_GE(m.min_clearance, 0.0) << "collision (oracle)";
  EXPECT_EQ(m.plan_failures, 0);
  EXPECT_LE(m.omega_sign_flips, 6) << "oscillation";
  EXPECT_LE(m.max_steer_rate, sc.steer_rate + 1e-9);  // plant sanity
}

INSTANTIATE_TEST_SUITE_P(Phase0, ClosedLoop, ::testing::ValuesIn(scenarios()),
                         [](const ::testing::TestParamInfo<Scenario> &info) {
                           return info.param.name;
                         });

// Same inputs -> identical run (simulated time, no randomness).
TEST(ClosedLoopHarness, Deterministic) {
  const auto params = shippedParams();
  const Scenario sc = scenarios().front();
  const Metrics a = runScenario(sc, params);
  const Metrics b = runScenario(sc, params);
  EXPECT_EQ(a.csv(sc.name), b.csv(sc.name));
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
