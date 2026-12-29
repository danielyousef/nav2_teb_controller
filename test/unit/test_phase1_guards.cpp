// Phase 1 regression tests (review findings C6, C10, C12, B1, S15) and the two
// "configuration must be runnable" tests from the work plan (07-config-build.md):
// schema defaults and the shipped example config load through the generated
// ParamListener (validators pass) and the components configure() builds from
// them can be constructed and plan.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <future>
#include <geometry_msgs/msg/twist.hpp>
#include <limits>
#include <memory>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "nav2_teb_controller/core/footprint.hpp"
#include "nav2_teb_controller/core/teb_utils.hpp"
#include "nav2_teb_controller/obstacles/esdf.hpp"
#include "nav2_teb_controller/planner/optimal_planner.hpp"
#include "nav2_teb_controller/teb_controller_parameters.hpp"

using namespace nav2_teb_controller;

namespace {

geometry_msgs::msg::PoseStamped pose(double x, double y) {
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.0;
  return p;
}

nav_msgs::msg::Path pathWithDuplicates() {
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (double x : {0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 3.0})
    path.poses.push_back(pose(x, 0.0));
  return path;
}

}  // namespace

// ── C6: dt = 0 for coincident poses ─────────────────────────────────────────

TEST(Phase1Guards, EstimateDeltaTPositiveForCoincidentPoses) {
  const PoseSE2 p(1.0, 2.0, 0.3);
  EXPECT_GE(estimateDeltaT(p, p, 0.5, 1.0), kMinTimeDiff);
  EXPECT_GE(estimateDeltaT(p, p, 0.5, 0.0), kMinTimeDiff);
}

TEST(Phase1Guards, InitFromPathWithDuplicatePosesHasPositiveDt) {
  TimedElasticBand teb;
  ASSERT_TRUE(initFromPath(teb, pathWithDuplicates(), 0.5, 0.0, true, 3, false, true));
  for (std::size_t i = 0; i < teb.sizeTimeDiffs(); ++i) {
    EXPECT_GT(teb.timeDiff(i), 0.0) << "dt " << i;
  }
}

// ── C10: min_samples <= 0 ────────────────────────────────────────────────────

TEST(Phase1Guards, InitFromPathRejectsMinSamplesBelowThreeWithoutHanging) {
  nav_msgs::msg::Path path;
  path.poses = {pose(0, 0), pose(1, 0)};
  for (int min_samples : {0, -1, 2}) {
    auto f = std::async(std::launch::async, [&] {
      TimedElasticBand teb;
      return initFromPath(teb, path, 0.5, 1.0, true, min_samples, false, true);
    });
    ASSERT_EQ(f.wait_for(std::chrono::seconds(2)), std::future_status::ready) << min_samples;
    EXPECT_FALSE(f.get()) << min_samples;
  }
}

TEST(Phase1Guards, AutoResizeNeverDropsBelowThreePoses) {
  TimedElasticBand teb;
  teb.addPose(PoseSE2(0, 0, 0));
  for (int i = 1; i <= 5; ++i)
    teb.addPoseAndTimeDiff(PoseSE2(0.001 * i, 0, 0), 0.001);
  autoResize(teb, 0.3, 0.1, 0.5, 1.0, 0.3, /*min_samples=*/0, 50, /*fast_mode=*/false);
  EXPECT_GE(teb.sizePoses(), 3u);
  EXPECT_EQ(teb.sizeTimeDiffs() + 1, teb.sizePoses());
}

// ── S15: degenerate ESDF grid, non-finite query ──────────────────────────────

TEST(Phase1Guards, EsdfDegenerateGridStaysUninitialized) {
  ObstacleMap2D esdf;
  const std::vector<uint8_t> one_cell = {254};
  esdf.update(one_cell.data(), 1, 1, 0.05, 0.0, 0.0, 254);
  EXPECT_FALSE(esdf.isInitialized());
  EXPECT_GE(esdf.queryDistance(0.0, 0.0), 1e5);
}

TEST(Phase1Guards, EsdfNonFiniteQueryReturnsOutOfBounds) {
  ObstacleMap2D esdf;
  std::vector<uint8_t> grid(20 * 20, 0);
  grid[10 * 20 + 10] = 254;
  esdf.update(grid.data(), 20, 20, 0.05, 0.0, 0.0, 254);
  ASSERT_TRUE(esdf.isInitialized());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_GE(esdf.queryDistance(nan, 0.5), 1e5);
  EXPECT_GE(esdf.queryDistance(0.5, inf), 1e5);
  const auto q = esdf.query(nan, nan);
  EXPECT_TRUE(std::isfinite(q.gradient.x()) && std::isfinite(q.gradient.y()));
}

// ── Runnable configuration: schema defaults and shipped example config ──────

namespace {

teb_controller::Params loadParams(const std::vector<std::string> &extra_args) {
  std::vector<std::string> args = {"--ros-args"};
  args.insert(args.end(), extra_args.begin(), extra_args.end());
  rclcpp::NodeOptions opts;
  opts.arguments(args);
  auto node = std::make_shared<rclcpp::Node>("controller_server", opts);
  teb_controller::ParamListener listener(node->get_node_parameters_interface());
  return listener.get_params();
}

// What TEBController::configure() builds from the params, minus ROS plumbing.
void expectConfigurationRuns(const teb_controller::Params &loaded) {
  auto params = loaded;
  const auto &fp = params.FollowPath.robot.footprint;
  Footprint footprint;
  ASSERT_NO_THROW(footprint = Footprint(fp.use_local_costmap, fp.model, fp.points));  // B1
  EXPECT_GT(params.FollowPath.robot.v_max_theta, 0.0);                                // C12
  EXPECT_GE(params.FollowPath.trajectory.min_samples, 3);                             // C10

  params.FollowPath.weights.weight_obstacle = 0.0;  // no costmap / ESDF here
  params.FollowPath.weights.weight_inflation = 0.0;
  DiscreteTEBPlanner planner(params, footprint, nullptr);
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int i = 0; i <= 20; ++i)
    path.poses.push_back(pose(0.1 * i, 0.02 * i));
  ASSERT_TRUE(planner.plan(path, geometry_msgs::msg::Twist{}));
  const auto &teb = planner.getTEB();
  ASSERT_GE(teb.sizePoses(), 3u);
  for (std::size_t i = 0; i < teb.sizePoses(); ++i) {
    EXPECT_TRUE(std::isfinite(teb.pose(i).x()) && std::isfinite(teb.pose(i).y()) &&
                std::isfinite(teb.pose(i).theta()));
  }
}

}  // namespace

TEST(Phase1Config, SchemaDefaultsLoadAndRun) {
  teb_controller::Params params;
  ASSERT_NO_THROW(params = loadParams({}));
  EXPECT_DOUBLE_EQ(params.FollowPath.robot.v_max_y, 0.0);  // holonomic only when asked for
  expectConfigurationRuns(params);
}

TEST(Phase1Config, ShippedExampleConfigLoadsAndRuns) {
  const std::string yaml = std::string(TEB_SOURCE_DIR) + "/config/teb_controller_params.yaml";
  teb_controller::Params params;
  ASSERT_NO_THROW(params = loadParams({"--params-file", yaml}));
  EXPECT_EQ(params.FollowPath.robot.footprint.model, "circles");  // proves the file was read
  expectConfigurationRuns(params);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
