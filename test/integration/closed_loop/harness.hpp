#pragma once

// Phase-0 offline closed-loop harness (work plan 08, tier 1, without the ControlCore
// refactor): the controller pipeline of TEBController::computeVelocityCommands is composed
// from its components (PathHandler -> DiscreteTEBPlanner -> checkFeasibility ->
// BandController) and driven on simulated time against a tricycle plant with a 360 deg
// steered drive wheel. Deterministic and faster than real time; no ROS graph, no TF tree.
//
// Keep the control step in runScenario in sync with TEBController::computeVelocityCommands.

#include <angles/angles.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "nav2_teb_controller/band_controller/band_controller.hpp"
#include "nav2_teb_controller/band_controller/feed_forward_controller.hpp"
#include "nav2_teb_controller/core/footprint.hpp"
#include "nav2_teb_controller/core/teb_utils.hpp"
#include "nav2_teb_controller/obstacles/esdf.hpp"
#include "nav2_teb_controller/path_handler.hpp"
#include "nav2_teb_controller/planner/optimal_planner.hpp"
#include "nav2_teb_controller/teb_controller_parameters.hpp"

namespace nav2_teb_controller::closed_loop {

// ── geometry helpers ─────────────────────────────────────────────────────────

inline geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw) {
  geometry_msgs::msg::PoseStamped ps;
  ps.header.frame_id = "map";
  ps.pose.position.x = x;
  ps.pose.position.y = y;
  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  ps.pose.orientation.x = q.x();
  ps.pose.orientation.y = q.y();
  ps.pose.orientation.z = q.z();
  ps.pose.orientation.w = q.w();
  return ps;
}

// Global plan builder: appends poses with tangent headings (like a Hybrid-A* plan).
struct PlanBuilder {
  nav_msgs::msg::Path path;
  double spacing = 0.05;
  double x = 0, y = 0, yaw = 0;

  PlanBuilder(double x0, double y0, double yaw0) : x(x0), y(y0), yaw(yaw0) {
    path.header.frame_id = "map";
    path.poses.push_back(makePose(x, y, yaw));
  }
  PlanBuilder &straight(double length) {
    const int n = std::max(1, static_cast<int>(std::round(length / spacing)));
    const double step = length / n;
    for (int i = 0; i < n; ++i) {
      x += step * std::cos(yaw);
      y += step * std::sin(yaw);
      path.poses.push_back(makePose(x, y, yaw));
    }
    return *this;
  }
  // signed angle: > 0 turns left
  PlanBuilder &arc(double radius, double angle) {
    const double arc_len = std::abs(angle) * radius;
    const int n = std::max(1, static_cast<int>(std::round(arc_len / spacing)));
    const double dth = angle / n;
    const double chord = 2.0 * radius * std::sin(std::abs(dth) / 2.0);
    for (int i = 0; i < n; ++i) {
      const double mid = yaw + dth / 2.0;
      x += chord * std::cos(mid);
      y += chord * std::sin(mid);
      yaw = angles::normalize_angle(yaw + dth);
      path.poses.push_back(makePose(x, y, yaw));
    }
    return *this;
  }
};

// ── world ─────────────────────────────────────────────────────────────────────

struct Rect {
  double x0, y0, x1, y1;  // lethal axis-aligned rectangle [m]
};

struct World {
  nav2_costmap_2d::Costmap2D costmap;
  std::vector<std::pair<unsigned, unsigned>> lethal;  // cells, for the oracle

  World(double size, double res, const std::vector<Rect> &rects)
      : costmap(static_cast<unsigned>(size / res), static_cast<unsigned>(size / res), res,
                -size / 2.0, -size / 2.0, nav2_costmap_2d::FREE_SPACE) {
    for (const auto &r : rects) {
      for (unsigned my = 0; my < costmap.getSizeInCellsY(); ++my) {
        for (unsigned mx = 0; mx < costmap.getSizeInCellsX(); ++mx) {
          double wx, wy;
          costmap.mapToWorld(mx, my, wx, wy);
          if (wx >= r.x0 && wx <= r.x1 && wy >= r.y0 && wy <= r.y1) {
            costmap.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
            lethal.emplace_back(mx, my);
          }
        }
      }
    }
  }

  // Oracle: exact distance from the footprint circles at the true pose to the lethal cell
  // squares, minus the circle radius (< 0 = collision). Independent of the ESDF.
  double clearance(const Footprint &fp, double x, double y, double th) const {
    const double half = costmap.getResolution() / 2.0;
    double best = 1e9;
    const double c = std::cos(th), s = std::sin(th);
    for (const auto &circ : fp.circles()) {
      const double cx = x + c * circ.offset.x() - s * circ.offset.y();
      const double cy = y + s * circ.offset.x() + c * circ.offset.y();
      for (const auto &cell : lethal) {
        double wx, wy;
        costmap.mapToWorld(cell.first, cell.second, wx, wy);
        const double dx = std::max(0.0, std::abs(cx - wx) - half);
        const double dy = std::max(0.0, std::abs(cy - wy) - half);
        best = std::min(best, std::hypot(dx, dy) - circ.radius);
      }
    }
    return best;
  }
};

// ── plant: tricycle, 360 deg steered drive wheel (atan2 convention) ──────────

struct TricyclePlant {
  double wheelbase = 1.055;
  double steer_rate = 0.5;  // actuator rate limit [rad/s]
  double steer_tau = 0.05;  // first-order lag [s] (0 = none)
  double x = 0, y = 0, th = 0, steer = 0, speed = 0;
  double v = 0, omega = 0;
  double last_steer_rate = 0;

  void step(const geometry_msgs::msg::Twist &cmd, double dt) {
    auto [w_cmd, steer_cmd] = convertTwistToAckermann(cmd, wheelbase, steer);
    if (std::abs(w_cmd) < 1e-9) {
      steer_cmd = steer;  // standstill: the wheel keeps its angle
    }
    const double err = angles::normalize_angle(steer_cmd - steer);
    const double lag_step = steer_tau > 0.0 ? err * std::min(1.0, dt / steer_tau) : err;
    const double step = std::clamp(lag_step, -steer_rate * dt, steer_rate * dt);
    steer = angles::normalize_angle(steer + step);
    last_steer_rate = std::abs(step) / dt;
    speed = w_cmd;
    v = speed * std::cos(steer);
    omega = speed * std::sin(steer) / wheelbase;
    const double mid = th + 0.5 * omega * dt;
    x += v * std::cos(mid) * dt;
    y += v * std::sin(mid) * dt;
    th = angles::normalize_angle(th + omega * dt);
  }
};

// ── scenario + metrics ───────────────────────────────────────────────────────

struct Scenario {
  std::string name;
  nav_msgs::msg::Path plan;
  std::vector<Rect> obstacles;
  double timeout = 60.0;  // simulated seconds
  double xy_tol = 0.03;   // shipped Nav2 goal checker
  double yaw_tol = 0.03;
  double steer_rate = 0.5;  // plant actuator [rad/s]
  double steer_tau = 0.05;
  double world_size = 24.0;
  double world_res = 0.05;
};

struct Metrics {
  bool reached = false;
  bool finite = true;
  double time_to_goal = -1;
  double final_xy_err = 0, final_yaw_err = 0;
  double max_cross_track = 0;
  double min_clearance = 1e9;
  double total_rotation = 0;  // integral |omega| [rad]
  int omega_sign_flips = 0;   // |omega| > 0.05 rad/s sign changes
  double max_steer_rate = 0;  // actuator [rad/s]
  int plan_failures = 0;
  int collision_stops = 0;
  double max_tick_ms = 0;
  int ticks = 0;

  static std::string csvHeader() {
    return "scenario,reached,time_to_goal_s,final_xy_err_m,final_yaw_err_rad,max_cross_track_m,"
           "min_clearance_m,total_rotation_deg,omega_sign_flips,max_steer_rate,plan_failures,"
           "collision_stops,ticks";
  }
  std::string csv(const std::string &name) const {
    char clr[32];
    if (min_clearance > 1e8) {
      std::snprintf(clr, sizeof(clr), "n/a");  // no obstacles in the scenario
    } else {
      std::snprintf(clr, sizeof(clr), "%.3f", min_clearance);
    }
    char buf[512];
    std::snprintf(buf, sizeof(buf), "%s,%d,%.2f,%.4f,%.4f,%.3f,%s,%.1f,%d,%.3f,%d,%d,%d",
                  name.c_str(), reached ? 1 : 0, time_to_goal, final_xy_err, final_yaw_err,
                  max_cross_track, clr, total_rotation * 180.0 / M_PI, omega_sign_flips,
                  max_steer_rate, plan_failures, collision_stops, ticks);
    return buf;
  }
};

inline double distanceToPolyline(const nav_msgs::msg::Path &plan, double x, double y) {
  double best = 1e9;
  for (std::size_t i = 0; i + 1 < plan.poses.size(); ++i) {
    const double ax = plan.poses[i].pose.position.x, ay = plan.poses[i].pose.position.y;
    const double bx = plan.poses[i + 1].pose.position.x, by = plan.poses[i + 1].pose.position.y;
    const double vx = bx - ax, vy = by - ay;
    const double len2 = vx * vx + vy * vy;
    const double t = len2 > 0 ? std::clamp(((x - ax) * vx + (y - ay) * vy) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, std::hypot(x - (ax + t * vx), y - (ay + t * vy)));
  }
  return best;
}

inline double yawOf(const geometry_msgs::msg::PoseStamped &p) {
  const auto &q = p.pose.orientation;
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// ── runner ────────────────────────────────────────────────────────────────────

inline Metrics runScenario(const Scenario &sc, const teb_controller::Params &params,
                           const std::string &csv_path = "") {
  Metrics m;
  const auto &fpp = params.FollowPath.robot.footprint;
  const Footprint footprint(fpp.use_local_costmap, fpp.model, fpp.points);
  World world(sc.world_size, sc.world_res, sc.obstacles);

  ObstacleMap2D esdf;
  esdf.update(world.costmap);
  DiscreteTEBPlanner planner(params, footprint, nullptr);  // no Costmap2DROS offline
  planner.setObstacleMap(&esdf);
  FeedForwardController band;
  band.configure(params);
  tf2_ros::Buffer tf(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME));
  PathHandler path_handler(params, tf);
  path_handler.reset();

  TricyclePlant plant;
  plant.wheelbase = params.FollowPath.robot.wheelbase;
  plant.steer_rate = sc.steer_rate;
  plant.steer_tau = sc.steer_tau;
  const auto &start = sc.plan.poses.front();
  plant.x = start.pose.position.x;
  plant.y = start.pose.position.y;
  plant.th = yawOf(start);

  const auto &goal = sc.plan.poses.back();
  const double gx = goal.pose.position.x, gy = goal.pose.position.y, gyaw = yawOf(goal);
  const double dt = 0.05;  // controller_frequency 20 Hz
  const double esdf_period = params.FollowPath.obstacles.costmap_converter_rate > 0
                                 ? 1.0 / params.FollowPath.obstacles.costmap_converter_rate
                                 : 0.0;
  double last_esdf = 0.0;

  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    csv << "t,x,y,theta,steer,v,omega,cmd_v,cmd_w,band_size,clearance\n";
  }

  double prev_sign = 0;
  const int max_ticks = static_cast<int>(sc.timeout / dt);
  for (int tick = 0; tick < max_ticks; ++tick) {
    const double t = tick * dt;
    m.ticks = tick + 1;
    // ESDF throttle as in the controller (static world: only the cadence matters)
    if (t - last_esdf >= esdf_period) {
      esdf.update(world.costmap);
      last_esdf = t;
    }

    const auto robot_pose = makePose(plant.x, plant.y, plant.th);
    geometry_msgs::msg::Twist robot_vel;
    robot_vel.linear.x = plant.v;
    robot_vel.angular.z = plant.omega;
    geometry_msgs::msg::Twist cmd;

    const auto t0 = std::chrono::steady_clock::now();
    nav_msgs::msg::Path local;
    int goal_idx = -1;
    if (path_handler.prepareLocalPlan(sc.plan, robot_pose, robot_vel,
                                      rclcpp::Time(static_cast<int64_t>(t * 1e9)), world.costmap,
                                      "map", local, goal_idx)) {
      const bool final_goal = goal_idx == static_cast<int>(sc.plan.poses.size()) - 1 ||
                              params.FollowPath.optimizer.fix_goal;
      planner.setFixedGoal(final_goal);
      ackermann_msgs::msg::AckermannDrive fb;
      fb.steering_angle = plant.steer;
      fb.speed = plant.speed;
      planner.setFeedback(fb);
      if (!planner.plan(local, robot_vel) || planner.hasDiverged()) {
        planner.clear();
        ++m.plan_failures;
      } else {
        const auto &teb = planner.getTEB();
        const int idx =
            checkFeasibility(teb, esdf, footprint, params.FollowPath.obstacles.feasibility_check);
        if (idx >= 0) {
          ++m.collision_stops;
        } else if (params.FollowPath.path_tracker.activate) {
          cmd = band.computeCommand(teb, robot_pose, robot_vel, plant.steer, dt);
        }
      }
    }
    const double tick_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    m.max_tick_ms = std::max(m.max_tick_ms, tick_ms);
    if (!std::isfinite(cmd.linear.x) || !std::isfinite(cmd.angular.z)) {
      m.finite = false;
      cmd = geometry_msgs::msg::Twist{};
    }

    plant.step(cmd, dt);

    // metrics on the true state
    const double clr =
        world.lethal.empty() ? 1e9 : world.clearance(footprint, plant.x, plant.y, plant.th);
    m.min_clearance = std::min(m.min_clearance, clr);
    m.max_cross_track = std::max(m.max_cross_track, distanceToPolyline(sc.plan, plant.x, plant.y));
    m.total_rotation += std::abs(plant.omega) * dt;
    m.max_steer_rate = std::max(m.max_steer_rate, plant.last_steer_rate);
    if (std::abs(plant.omega) > 0.05) {
      const double sgn = plant.omega > 0 ? 1.0 : -1.0;
      if (prev_sign != 0 && sgn != prev_sign)
        ++m.omega_sign_flips;
      prev_sign = sgn;
    }
    if (csv.is_open()) {
      csv << t << "," << plant.x << "," << plant.y << "," << plant.th << "," << plant.steer << ","
          << plant.v << "," << plant.omega << "," << cmd.linear.x << "," << cmd.angular.z << ","
          << planner.getTEB().sizePoses() << "," << clr << "\n";
    }

    m.final_xy_err = std::hypot(plant.x - gx, plant.y - gy);
    m.final_yaw_err = std::abs(angles::normalize_angle(plant.th - gyaw));
    if (m.final_xy_err < sc.xy_tol && m.final_yaw_err < sc.yaw_tol) {
      m.reached = true;
      m.time_to_goal = t + dt;
      break;
    }
  }
  return m;
}

}  // namespace nav2_teb_controller::closed_loop
