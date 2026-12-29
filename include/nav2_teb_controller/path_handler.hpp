#pragma once

#include <tf2/transform_datatypes.h>
#include <tf2_ros/buffer.h>

#include <cstddef>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_teb_controller/teb_controller_parameters.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/time.hpp"

namespace nav2_teb_controller {

// Encapsulates step 2 of TEBController::computeVelocityCommands: extracting the local
// lookahead window from the global plan (TF lookup + prune + transform/trim + overwrite of
// the start pose with the measured robot pose).
//
// NOTE: the costmap is taken as an argument to prepareLocalPlan (queried live every tick by
// the controller) rather than captured at construction. A rolling/local Costmap2D object can
// be replaced or be zero-sized after configure(), so a configure-time reference would go
// stale and break the trim distance threshold.
class PathHandler {
public:
  PathHandler(const teb_controller::Params &params, tf2_ros::Buffer &tf);

  // Prepare the local plan. Returns false (and an empty plan) on TF failure. On success,
  // `out_local_plan` holds the transformed/trimmed plan (start pose == robot_pose) and
  // `out_goal_idx` is the index into the *unmodified* global plan of the last included pose.
  // `costmap` / `global_frame` are the *live* costmap + its global frame, queried by the
  // caller each tick. Progress along the plan is kept across ticks (monotonic, C4); call
  // reset() whenever a new global plan is set.
  bool prepareLocalPlan(const nav_msgs::msg::Path &global_plan,
                        const geometry_msgs::msg::PoseStamped &robot_pose,
                        const geometry_msgs::msg::Twist &robot_vel, const rclcpp::Time &now,
                        const nav2_costmap_2d::Costmap2D &costmap, const std::string &global_frame,
                        nav_msgs::msg::Path &out_local_plan, int &out_goal_idx);

  // Forget the progress along the plan (new global plan).
  void reset();

  // Index into the global plan of the pose nearest to the robot (last tick).
  [[nodiscard]] std::size_t progressIndex() const { return progress_idx_; }

private:
  // Extra arc length [m] of the forward search window beyond 2 * prune distance.
  static constexpr double kProgressWindowMargin = 1.0;
  // Robot farther than this [m] from every pose in the window -> forward search of the rest.
  static constexpr double kProgressFallbackDist = 1.0;

  std::size_t findProgress(const nav_msgs::msg::Path &global_plan, const tf2::Vector3 &robot_plan,
                           double prune_dist, double *best_sq_dist);

  nav_msgs::msg::Path trimFromProgress(const tf2::Transform &plan_to_global,
                                       const nav_msgs::msg::Path &global_plan,
                                       const geometry_msgs::msg::PoseStamped &global_pose,
                                       const nav2_costmap_2d::Costmap2D &costmap,
                                       const std::string &global_frame, const rclcpp::Time &now,
                                       double prune_dist, double max_plan_length,
                                       int *current_goal_idx);

  const teb_controller::Params *params_{nullptr};
  tf2_ros::Buffer &tf_;
  std::size_t progress_idx_{0};
};

}  // namespace nav2_teb_controller
