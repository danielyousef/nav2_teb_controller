#include "nav2_teb_controller/path_handler.hpp"

#include <tf2/transform_datatypes.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <nav2_util/geometry_utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace nav2_teb_controller {

PathHandler::PathHandler(const teb_controller::Params &params, tf2_ros::Buffer &tf)
    : params_(&params), tf_(tf) {}

bool PathHandler::prepareLocalPlan(const nav_msgs::msg::Path &global_plan,
                                   const geometry_msgs::msg::PoseStamped &robot_pose,
                                   const geometry_msgs::msg::Twist &robot_vel,
                                   const rclcpp::Time &now,
                                   const nav2_costmap_2d::Costmap2D &costmap,
                                   const std::string &global_frame,
                                   nav_msgs::msg::Path &out_local_plan, int &out_goal_idx) {
  const double prune_dist = params_->FollowPath.trajectory.global_plan_prune_distance;
  const double global_plan_lookahead =
      params_->FollowPath.trajectory.max_global_plan_lookahead_dist;
  // C9: was std::clamp(lookahead, v * 5, lookahead) - lo > hi (UB) once v * 5 > lookahead, and
  // otherwise always `lookahead`, i.e. the speed-based term never had an effect. Same result
  // without the UB; a speed-based horizon would need its own parameters (owner decision).
  (void)robot_vel;
  const double path_length = global_plan_lookahead;

  // Single latest-known transform lookup (plan frame -> global frame). The previous
  // stamped-time lookup (plan stamp) blocked up to its timeout whenever the exact stamped
  // transform was not cached yet. TimePointZero uses the newest available transform; the
  // plan frame is quasi-static, so this is equivalent except that it never blocks.
  const std::string plan_frame =
      global_plan.poses.empty() ? "" : global_plan.poses.front().header.frame_id;
  tf2::Transform plan_to_global;
  try {
    const geometry_msgs::msg::TransformStamped plan_to_global_stamped =
        tf_.lookupTransform(global_frame, plan_frame, tf2::TimePointZero);
    const auto &t = plan_to_global_stamped.transform;
    plan_to_global =
        tf2::Transform(tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
                       tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
  } catch (const tf2::TransformException &ex) {
    RCLCPP_DEBUG(rclcpp::get_logger("TEBController"), "TF transform failed: %s", ex.what());
    out_local_plan = nav_msgs::msg::Path{};
    out_goal_idx = -1;
    return false;
  }

  if (global_plan.poses.empty()) {
    out_local_plan = nav_msgs::msg::Path{};
    out_goal_idx = -1;
    return false;
  }

  out_local_plan = trimFromProgress(plan_to_global, global_plan, robot_pose, costmap, global_frame,
                                    now, prune_dist, path_length, &out_goal_idx);
  if (out_local_plan.poses.empty()) {
    return false;
  }

  // Overwrite start with actual robot pose so TEB can use plan as initial trajectory.
  if (out_local_plan.poses.size() == 1) {  // plan only contains the goal
    out_local_plan.poses.insert(out_local_plan.poses.begin(), geometry_msgs::msg::PoseStamped());
  }
  out_local_plan.poses.front() = robot_pose;
  return true;
}

void PathHandler::reset() {
  progress_idx_ = 0;
}

std::size_t PathHandler::findProgress(const nav_msgs::msg::Path &global_plan,
                                      const tf2::Vector3 &robot_plan, double prune_dist,
                                      double *best_sq_dist) {
  const auto &poses = global_plan.poses;
  const std::size_t n = poses.size();
  if (progress_idx_ >= n) {
    progress_idx_ = 0;  // plan was replaced (shorter) without setPlan()
  }
  auto sq = [&](std::size_t k) {
    const double dx = robot_plan.x() - poses[k].pose.position.x;
    const double dy = robot_plan.y() - poses[k].pose.position.y;
    return dx * dx + dy * dy;
  };

  // C4: progress along the plan is monotonic. Search the nearest pose only in a forward
  // window (by arc length) from the last progress index, so an out-and-back / overlapping
  // path can never jump to the other leg.
  const double window = 2.0 * prune_dist + kProgressWindowMargin;
  std::size_t nearest = progress_idx_;
  double best = sq(nearest);
  double arc = 0.0;
  for (std::size_t k = progress_idx_ + 1; k < n; ++k) {
    arc += std::hypot(poses[k].pose.position.x - poses[k - 1].pose.position.x,
                      poses[k].pose.position.y - poses[k - 1].pose.position.y);
    if (arc > window) {
      break;
    }
    const double d = sq(k);
    if (d < best) {
      best = d;
      nearest = k;
    }
  }

  // Robot not near the window (first tick on a plan that does not start at the robot,
  // recovery, manual push): search the rest of the plan, still forward-only.
  const double fallback = std::max(prune_dist, kProgressFallbackDist);
  if (best > fallback * fallback) {
    for (std::size_t k = progress_idx_; k < n; ++k) {
      const double d = sq(k);
      if (d < best) {
        best = d;
        nearest = k;
      }
    }
  }

  progress_idx_ = nearest;
  if (best_sq_dist) {
    *best_sq_dist = best;
  }
  return nearest;
}

nav_msgs::msg::Path PathHandler::trimFromProgress(
    const tf2::Transform &plan_to_global, const nav_msgs::msg::Path &global_plan,
    const geometry_msgs::msg::PoseStamped &global_pose, const nav2_costmap_2d::Costmap2D &costmap,
    const std::string &global_frame, const rclcpp::Time &now, double prune_dist,
    double max_plan_length, int *current_goal_idx) {
  nav_msgs::msg::Path transformed_path;

  // Robot pose (global frame) → plan frame by pure math (no TF lookup, no blocking)
  const tf2::Vector3 robot_global(global_pose.pose.position.x, global_pose.pose.position.y, 0.0);
  const tf2::Vector3 robot_plan = plan_to_global.inverse() * robot_global;

  const double dist_threshold =
      std::max(costmap.getSizeInCellsX() * costmap.getResolution() / 2.0,
               costmap.getSizeInCellsY() * costmap.getResolution() / 2.0) *
      0.85;
  const double sq_dist_threshold = dist_threshold * dist_threshold;

  double sq_dist = 0.0;
  int i = static_cast<int>(findProgress(global_plan, robot_plan, prune_dist, &sq_dist));

  // tf2::Transform → stamped message once; doTransform below is pure math.
  geometry_msgs::msg::TransformStamped plan_to_global_msg;
  plan_to_global_msg.header.frame_id = global_frame;
  plan_to_global_msg.header.stamp = now;
  plan_to_global_msg.transform.translation.x = plan_to_global.getOrigin().x();
  plan_to_global_msg.transform.translation.y = plan_to_global.getOrigin().y();
  plan_to_global_msg.transform.translation.z = plan_to_global.getOrigin().z();
  const tf2::Quaternion plan_to_global_rot = plan_to_global.getRotation();
  plan_to_global_msg.transform.rotation.x = plan_to_global_rot.x();
  plan_to_global_msg.transform.rotation.y = plan_to_global_rot.y();
  plan_to_global_msg.transform.rotation.z = plan_to_global_rot.z();
  plan_to_global_msg.transform.rotation.w = plan_to_global_rot.w();

  geometry_msgs::msg::PoseStamped newer_pose;
  double plan_length = 0.0;
  const int start = i;
  while (i < static_cast<int>(global_plan.poses.size()) && sq_dist <= sq_dist_threshold &&
         (max_plan_length <= 0.0 || plan_length <= max_plan_length)) {
    tf2::doTransform(global_plan.poses[i], newer_pose, plan_to_global_msg);
    transformed_path.poses.push_back(newer_pose);
    double dx = robot_plan.x() - global_plan.poses[i].pose.position.x;
    double dy = robot_plan.y() - global_plan.poses[i].pose.position.y;
    sq_dist = dx * dx + dy * dy;
    if (i > start && max_plan_length > 0.0)
      plan_length += nav2_util::geometry_utils::euclidean_distance(global_plan.poses[i - 1].pose,
                                                                   global_plan.poses[i].pose);
    ++i;
  }

  // Robot too far from the plan (C17, inherited from upstream TEB): plan = [robot, final goal].
  const bool empty_branch = transformed_path.poses.empty();
  if (empty_branch) {
    tf2::doTransform(global_plan.poses.back(), newer_pose, plan_to_global_msg);
    transformed_path.poses.push_back(newer_pose);
  }
  // C4: index into the *unmodified* global plan, so `goal_idx == size - 1` detects the final goal.
  if (current_goal_idx) {
    *current_goal_idx = empty_branch ? int(global_plan.poses.size()) - 1 : i - 1;
  }

  return transformed_path;
}

}  // namespace nav2_teb_controller
