#include <gtest/gtest.h>
#include <tf2_ros/buffer.h>

#include <memory>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/time.hpp>
#include <vector>

#include "nav2_teb_controller/path_handler.hpp"

using namespace nav2_teb_controller;

namespace {

teb_controller::Params makeParams() {
  teb_controller::Params p;
  p.FollowPath.trajectory.global_plan_prune_distance = 0.5;
  p.FollowPath.trajectory.max_global_plan_lookahead_dist = 5.0;
  return p;
}

nav_msgs::msg::Path makeGlobalPlan() {
  nav_msgs::msg::Path plan;
  plan.header.frame_id = "plan";
  for (double x = 0.0; x <= 1.0; x += 0.25) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "plan";
    ps.pose.position.x = x;
    plan.poses.push_back(ps);
  }
  return plan;
}

geometry_msgs::msg::PoseStamped makeRobot(double x) {
  geometry_msgs::msg::PoseStamped robot;
  robot.header.frame_id = "map";
  robot.pose.position.x = x;
  robot.pose.orientation.w = 1.0;
  return robot;
}

}  // namespace

TEST(PathHandler, TransformsAndTrimsPlan) {
  auto params = makeParams();
  tf2_ros::Buffer tf(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME));
  geometry_msgs::msg::TransformStamped ts;
  ts.header.frame_id = "map";
  ts.child_frame_id = "plan";
  ts.header.stamp = rclcpp::Time(0, 0);
  ts.transform.rotation.w = 1.0;
  tf.setTransform(ts, "test");

  nav2_costmap_2d::Costmap2D costmap(10, 10, 0.1, 0.0, 0.0, 0);

  PathHandler ph(params, tf);

  auto global_plan = makeGlobalPlan();
  nav_msgs::msg::Path local;
  int goal_idx = -1;
  bool ok = ph.prepareLocalPlan(global_plan, makeRobot(0.6), geometry_msgs::msg::Twist{},
                                rclcpp::Time(0, 0), costmap, "map", local, goal_idx);
  EXPECT_TRUE(ok);
  ASSERT_FALSE(local.poses.empty());
  // start pose overwritten with the robot pose
  EXPECT_NEAR(local.poses.front().pose.position.x, 0.6, 1e-6);
  EXPECT_GE(goal_idx, 0);
}

TEST(PathHandler, TfFailureReturnsFalse) {
  auto params = makeParams();
  tf2_ros::Buffer tf(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME));  // no transform set
  nav2_costmap_2d::Costmap2D costmap(10, 10, 0.1, 0.0, 0.0, 0);

  PathHandler ph(params, tf);
  auto global_plan = makeGlobalPlan();
  nav_msgs::msg::Path local;
  int goal_idx = -1;
  bool ok = ph.prepareLocalPlan(global_plan, makeRobot(0.6), geometry_msgs::msg::Twist{},
                                rclcpp::Time(0, 0), costmap, "map", local, goal_idx);
  EXPECT_FALSE(ok);
}

// ── C4: plan progress / goal index ───────────────────────────────────────────

namespace {

struct Harness {
  teb_controller::Params params = makeParams();
  tf2_ros::Buffer tf{std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME)};
  nav2_costmap_2d::Costmap2D costmap{100, 100, 0.1, -5.0, -5.0, 0};  // 10 x 10 m
  PathHandler ph{params, tf};
  Harness() {
    geometry_msgs::msg::TransformStamped ts;
    ts.header.frame_id = "map";
    ts.child_frame_id = "plan";
    ts.header.stamp = rclcpp::Time(0, 0);
    ts.transform.rotation.w = 1.0;
    tf.setTransform(ts, "test", true);
  }
  bool run(const nav_msgs::msg::Path &plan, double x, double y, nav_msgs::msg::Path &local,
           int &goal_idx) {
    auto robot = makeRobot(x);
    robot.pose.position.y = y;
    return ph.prepareLocalPlan(plan, robot, geometry_msgs::msg::Twist{}, rclcpp::Time(0, 0),
                               costmap, "map", local, goal_idx);
  }
};

nav_msgs::msg::Path linePlan(const std::vector<double> &xs) {
  nav_msgs::msg::Path plan;
  plan.header.frame_id = "plan";
  for (double x : xs) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "plan";
    ps.pose.position.x = x;
    ps.pose.orientation.w = 1.0;
    plan.poses.push_back(ps);
  }
  return plan;
}

// 0 -> 2 m -> 0 along the x axis (both legs on the same line), 0.1 m spacing.
nav_msgs::msg::Path outAndBack() {
  std::vector<double> xs;
  for (int k = 0; k <= 20; ++k)
    xs.push_back(0.1 * k);
  for (int k = 19; k >= 0; --k)
    xs.push_back(0.1 * k);
  return linePlan(xs);
}

}  // namespace

// Review C4: goal_idx used to index the pruned copy (3 instead of 4 here), so the final
// goal was never detected once anything was pruned.
TEST(PathHandler, GoalIndexRefersToUnmodifiedGlobalPlan) {
  Harness h;
  const auto plan = makeGlobalPlan();  // 5 poses, x = 0 .. 1
  nav_msgs::msg::Path local;
  int goal_idx = -1;
  ASSERT_TRUE(h.run(plan, 0.6, 0.0, local, goal_idx));
  EXPECT_EQ(goal_idx, static_cast<int>(plan.poses.size()) - 1);
}

// Review C4: on the return leg of an out-and-back path the local plan must continue on the
// return leg (towards x = 0), not lock onto the outbound leg at the same position.
TEST(PathHandler, OutAndBackStaysOnCurrentLeg) {
  Harness h;
  const auto plan = outAndBack();
  nav_msgs::msg::Path local;
  int goal_idx = -1;
  // drive out to the far end and back to x = 0.5, one tick per 5 cm
  std::vector<double> track;
  for (int k = 0; k <= 40; ++k)
    track.push_back(0.05 * k);
  for (int k = 39; k >= 10; --k)
    track.push_back(0.05 * k);
  for (double x : track)
    ASSERT_TRUE(h.run(plan, x, 0.0, local, goal_idx));
  ASSERT_GE(local.poses.size(), 2u);
  EXPECT_LT(local.poses[1].pose.position.x, 0.5);  // heading back towards 0
  EXPECT_GT(h.ph.progressIndex(), 20u);            // progress is on the return leg
  EXPECT_EQ(goal_idx, static_cast<int>(plan.poses.size()) - 1);
}

TEST(PathHandler, ProgressIsMonotonicAndResetRestartsIt) {
  Harness h;
  const auto plan = outAndBack();
  nav_msgs::msg::Path local;
  int goal_idx = -1;
  for (double x = 0.0; x <= 1.5; x += 0.05)
    ASSERT_TRUE(h.run(plan, x, 0.0, local, goal_idx));
  const std::size_t progress = h.ph.progressIndex();
  EXPECT_GE(progress, 14u);
  // robot pushed back (e.g. recovery backup): progress does not move backwards
  ASSERT_TRUE(h.run(plan, 1.0, 0.0, local, goal_idx));
  EXPECT_GE(h.ph.progressIndex(), progress);
  // new plan -> reset -> search starts at the plan start again
  h.ph.reset();
  ASSERT_TRUE(h.run(plan, 0.2, 0.0, local, goal_idx));
  EXPECT_EQ(h.ph.progressIndex(), 2u);
}

// First tick with the robot far along the plan (beyond the search window): the forward
// fallback still finds the right place.
TEST(PathHandler, FallbackFindsRobotBeyondWindow) {
  Harness h;
  std::vector<double> xs;
  for (int k = 0; k <= 80; ++k)
    xs.push_back(0.05 * k);  // 0 .. 4 m
  const auto plan = linePlan(xs);
  nav_msgs::msg::Path local;
  int goal_idx = -1;
  ASSERT_TRUE(h.run(plan, 3.5, 0.0, local, goal_idx));  // 1.5 m beyond the 2 m window
  EXPECT_EQ(h.ph.progressIndex(), 70u);
  EXPECT_NEAR(local.poses[1].pose.position.x, 3.55, 1e-6);  // [0] is the robot pose
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
