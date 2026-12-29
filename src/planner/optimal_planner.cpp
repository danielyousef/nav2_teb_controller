#include "nav2_teb_controller/planner/optimal_planner.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_teb_controller/core/teb_utils.hpp"
#include "nav2_teb_controller/teb_profiler.hpp"

namespace nav2_teb_controller {

namespace {

#ifdef BENCHMARK_TESTING
std::string phaseSuffix(OptimizationPhase phase) {
  switch (phase) {
    case OptimizationPhase::Obstacles:
      return "obstacles";
    case OptimizationPhase::Kinodynamics:
      return "kinodynamics";
    default:
      return "full";
  }
}
#endif

}  // namespace

DiscreteTEBPlanner::DiscreteTEBPlanner(const teb_controller::Params &params,
                                       const Footprint &footprint,
                                       nav2_costmap_2d::Costmap2DROS *costmap_ros)
    : params_(params)
    , footprint_(footprint)
    , costmap_ros_(costmap_ros)
    , initialized_(true)
    , cost_(std::numeric_limits<double>::max()) {
  optimizer_ = initOptimizer();
  // obstacles_ = obstacles; // implement later
  // via_points_ = via_points;  // implement later
  // prefer_rotdir_ = RotType::none;  // implement later

  vel_start_ = {false, geometry_msgs::msg::Twist()};
  vel_goal_ = {false, geometry_msgs::msg::Twist()};
}

std::shared_ptr<g2o::SparseOptimizer> DiscreteTEBPlanner::initOptimizer() {
  // Parameter aus Config
  std::string solver_type = params_.FollowPath.optimizer.solver;
  std::string algorithm_type = params_.FollowPath.optimizer.algorithm;

  // Linear Solver Factory
  std::unique_ptr<g2o::BlockSolverX> block_solver;

  if (solver_type == "cholmod") {
    auto linear_solver =
        std::make_unique<g2o::LinearSolverCholmod<g2o::BlockSolverX::PoseMatrixType>>();
    linear_solver->setBlockOrdering(true);
    block_solver = std::make_unique<g2o::BlockSolverX>(std::move(linear_solver));
  } else if (solver_type == "eigen") {
    auto linear_solver =
        std::make_unique<g2o::LinearSolverEigen<g2o::BlockSolverX::PoseMatrixType>>();
    linear_solver->setBlockOrdering(true);
    block_solver = std::make_unique<g2o::BlockSolverX>(std::move(linear_solver));
  } else if (solver_type == "csparse") {
    auto linear_solver =
        std::make_unique<g2o::LinearSolverCSparse<g2o::BlockSolverX::PoseMatrixType>>();
    linear_solver->setBlockOrdering(true);
    block_solver = std::make_unique<g2o::BlockSolverX>(std::move(linear_solver));
  } else if (solver_type == "dense") {
    auto linear_solver =
        std::make_unique<g2o::LinearSolverDense<g2o::BlockSolverX::PoseMatrixType>>();
    block_solver = std::make_unique<g2o::BlockSolverX>(std::move(linear_solver));
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("optimal_planner"),
                 "Unknown solver '%s' - fallback to cholmod", solver_type.c_str());
    auto linear_solver =
        std::make_unique<g2o::LinearSolverCholmod<g2o::BlockSolverX::PoseMatrixType>>();
    linear_solver->setBlockOrdering(true);
    block_solver = std::make_unique<g2o::BlockSolverX>(std::move(linear_solver));
  }

  // Algorithm Factory
  std::unique_ptr<g2o::OptimizationAlgorithm> algorithm;
  if (algorithm_type == "gauss_newton") {
    algorithm = std::make_unique<g2o::OptimizationAlgorithmGaussNewton>(std::move(block_solver));
  } else if (algorithm_type == "levenberg_marquardt") {
    algorithm = std::make_unique<g2o::OptimizationAlgorithmLevenberg>(std::move(block_solver));
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("optimal_planner"), "Unknown algorithm '%s' - fallback to lm",
                 algorithm_type.c_str());
    algorithm = std::make_unique<g2o::OptimizationAlgorithmLevenberg>(std::move(block_solver));
  }

  std::shared_ptr<g2o::SparseOptimizer> optimizer = std::make_shared<g2o::SparseOptimizer>();
  optimizer->setAlgorithm(algorithm.release());
  optimizer->initMultiThreading();

  RCLCPP_INFO(rclcpp::get_logger("optimal_planner"), "Optimizer configured: %s + %s",
              solver_type.c_str(), algorithm_type.c_str());
  return optimizer;
}

bool DiscreteTEBPlanner::plan(const nav_msgs::msg::Path &initial_plan,
                              const geometry_msgs::msg::Twist &start_vel) {
  if (!initialized_)
    return false;
  if (initial_plan.poses.empty())
    return false;

  // read params
  double v_max_x = params_.FollowPath.robot.v_max_x;
  double v_max_theta = params_.FollowPath.robot.v_max_theta;
  double reinit_dist = params_.FollowPath.trajectory.reinit_dist;
  double reinit_angle = params_.FollowPath.trajectory.reinit_angle;
  double min_prune_distance = params_.FollowPath.trajectory.min_prune_distance;
  int min_samples = params_.FollowPath.trajectory.min_samples;
  int no_inner_iterations = params_.FollowPath.optimizer.no_inner_iterations;
  int no_outer_iterations = params_.FollowPath.optimizer.no_outer_iterations;
  bool overwrite_plan_orientation = params_.FollowPath.trajectory.overwrite_plan_orientation;
  bool allow_init_backward = params_.FollowPath.trajectory.allow_init_backward;
  bool free_goal_vel = params_.FollowPath.optimizer.free_goal_vel;
  bool final_goal = params_.FollowPath.optimizer.fix_goal;

  if (!teb_.isInit()) {
    // Cold start
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                "DiscreteTEBPlanner: Initialize new trajectory.");
    initFromPath(teb_, initial_plan, v_max_x, v_max_theta, overwrite_plan_orientation, min_samples,
                 allow_init_backward, final_goal);
  } else {
    // Warm start: check if goal has changed significantly
    const PoseSE2 start{initial_plan.poses.front().pose};
    const PoseSE2 goal{initial_plan.poses.back().pose};
    const double dist_to_goal = (goal.position() - teb_.backPose().position()).norm();
    const double angle_to_goal =
        std::abs(angles::normalize_angle(goal.theta() - teb_.backPose().theta()));
    const bool goal_changed = dist_to_goal > reinit_dist || angle_to_goal > reinit_angle;

    if (teb_.sizePoses() > 0 && !goal_changed)
      updateAndPrune(teb_, start, goal, min_samples, min_prune_distance);  // actual warm start
    else {
      // Goal too far away → reinit
      RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                  "DiscreteTEBPlanner: Goal to far away. Initialize new trajectory.");
      teb_.clear();
      initFromPath(teb_, initial_plan, v_max_x, v_max_theta, overwrite_plan_orientation,
                   min_samples, allow_init_backward, final_goal);
    }
  }
  // Set start velocity
  setVelocityStart(start_vel);
  // Goal velocity = zero (fixed)
  vel_goal_.first = !free_goal_vel;
  vel_goal_.second = geometry_msgs::msg::Twist();

#ifdef BENCHMARK_TESTING
  // Band size per tick — settles whether slow stretches are driven by an oversized
  // band (initFromPath has no max_samples cap) or by the optimizer's iteration count.
  tebProfiler().recordScalar("teb_size", static_cast<double>(teb_.sizePoses()));
#endif

  return optimizeTEB(no_inner_iterations, no_outer_iterations, false);
}

void DiscreteTEBPlanner::clear() {
  clearGraph();
  teb_.clear();
}

bool DiscreteTEBPlanner::optimizeTEB(int no_inner_iterations, int no_outer_iterations,
                                     bool compute_cost_afterwards) {
  // C16: optimization disabled -> keep the band as initialized / warm-started (documented
  // behaviour) instead of failing every plan (zero twist, robot never moves).
  if (!params_.FollowPath.optimizer.activate)
    return true;

  weight_multiplier_ = 1.0;
  optimized_ = false;

  if (params_.FollowPath.optimizer.stepwise_optimization) {
    int inner_per_phase = std::max(1, no_inner_iterations / 4);
    int outer_per_phase = std::max(1, no_outer_iterations / 4);
    int inner_last = std::max(1, no_inner_iterations - 2 * inner_per_phase);
    int outer_last = std::max(1, no_outer_iterations - 2 * outer_per_phase);

    // Phase 1: Obstacles + base kinematics (G3, diffdrive/carlike)
    if (!runPhase(inner_per_phase, outer_per_phase, false, OptimizationPhase::Obstacles)) {
      RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                  "DiscreteTEBPlanner: Obstacle phase failed.");
      return false;
    }

    // Phase 2: Kinodynamics — add velocity, acceleration, jerk, steering
    if (!runPhase(inner_per_phase, outer_per_phase, false, OptimizationPhase::Kinodynamics)) {
      RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                  "DiscreteTEBPlanner: Kinodynamics phase failed.");
      return false;
    }

    // Phase 3: Full — add efficiency edges (time optimal, shortest path, smoothness)
    if (!runPhase(inner_last, outer_last, compute_cost_afterwards, OptimizationPhase::Full)) {
      RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                  "DiscreteTEBPlanner: Full optimization phase failed.");
      return false;
    }
  } else {
    // Legacy single-phase mode
    if (!runPhase(no_inner_iterations, no_outer_iterations, compute_cost_afterwards,
                  OptimizationPhase::Full)) {
      RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                  "DiscreteTEBPlanner: Optimization failed.");
      return false;
    }
  }

  RCLCPP_DEBUG(rclcpp::get_logger("optimal_planner"), "DiscreteTEBPlanner: TEB optimized.");
  return true;
}

bool DiscreteTEBPlanner::runPhase(int no_inner_iterations, int no_outer_iterations,
                                  bool compute_cost_afterwards, OptimizationPhase phase) {
  bool success = false;
  double chi2_old_ = INFINITY;

  bool fast_mode = params_.FollowPath.optimizer.fast_mode;
  bool auto_resize = params_.FollowPath.trajectory.auto_resize;
  double dt_ref = params_.FollowPath.trajectory.dt_ref;
  double dt_hyst = params_.FollowPath.trajectory.dt_hyst;
  int min_samples = params_.FollowPath.trajectory.min_samples;
  int max_samples = params_.FollowPath.trajectory.max_samples;
  double min_seg_length = params_.FollowPath.trajectory.min_seg_length;
  double max_seg_length = params_.FollowPath.trajectory.max_seg_length;
  double max_angle_diff = params_.FollowPath.trajectory.max_angle_diff;
  double adapt_factor = params_.FollowPath.weights.weight_adapt_factor;
  const double early_exit_delta = params_.FollowPath.optimizer.early_exit_min_delta;

  // C7 / D9: the obstacle weight ramp restarts in every phase (previously the multiplier was
  // carried over and only read at graph build time, so later phases started pre-escalated
  // while the ramp never reached the edges of the running phase).
  weight_multiplier_ = 1.0;

  if (auto_resize) {
    PROFILE_BLOCK(std::string("auto_resize_") + phaseSuffix(phase));
    autoResize(teb_, dt_ref, dt_hyst, min_seg_length, max_seg_length, max_angle_diff, min_samples,
               max_samples, fast_mode);
  }

  {
    PROFILE_BLOCK(std::string("build_") + phaseSuffix(phase));
    success = buildGraph(phase);
  }
  if (!success) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                "DiscreteTEBPlanner: Building graph failed.");
    clearGraph();
    return false;
  }

  {
    PROFILE_BLOCK(std::string("optimize_") + phaseSuffix(phase));
    int outer_iters_done = 0;
    for (int i = 0; i < no_outer_iterations; ++i) {
      ++outer_iters_done;
      success = optimizeGraph(no_inner_iterations, false);
      if (!success) {
        RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                    "DiscreteTEBPlanner: Optimizing graph failed.");
        clearGraph();
        return false;
      }

      double chi2_current = optimizer_->chi2();
      const double delta = chi2_old_ - chi2_current;
      optimized_ = (std::abs(delta / std::max(chi2_old_, 1e-9)) < early_exit_delta);
      chi2_old_ = chi2_current;

      if (optimized_)
        break;

      if (i < no_outer_iterations - 1) {
        weight_multiplier_ *= adapt_factor;
        updateObstacleEdgeWeights();  // C7: apply the ramp to the edges of this phase
      }
    }
#ifdef BENCHMARK_TESTING
    // Outer iterations actually executed per phase (early exit vs full budget)
    tebProfiler().recordScalar(std::string("outer_iters_") + phaseSuffix(phase), outer_iters_done);
#endif
  }

  {
    PROFILE_BLOCK(std::string("writeback_") + phaseSuffix(phase));
    if (compute_cost_afterwards)
      computeCurrentCost();

    success = !hasDiverged();
    writeBackOptimizedValues();
    clearGraph();
  }

  return success;
}

bool DiscreteTEBPlanner::buildGraph(OptimizationPhase phase) {
  if (!optimizer_->edges().empty() || !optimizer_->vertices().empty())
    return false;

  bool divergence_detection = params_.FollowPath.optimizer.divergence_detection_enable;
  std::string robot_model = params_.FollowPath.robot.robot_model;
  optimizer_->setComputeBatchStatistics(false);  // not read any more (C15)
  (void)divergence_detection;

  AddTEBVertices();

  const bool holonomic = params_.FollowPath.robot.v_max_y > 0;

  // Obstacles — always present in every phase
  addEdgesESDFObstacles();

  // G3 continuity and kinematics — present from Obstacles phase onward
  addEdgesGeneric<EdgeG3Continuity, 1>({3, 2, 2, 0, 1},
                                       {params_.FollowPath.weights.weight_g3_continuity});
  if (robot_model == "diff_drive")
    addEdgesGeneric<EdgeKinematicsDiffDrive, 2>(
        {2, 0, 1, 0, 2}, {params_.FollowPath.weights.weight_kinematics_nh,
                          params_.FollowPath.weights.weight_kinematics_forward_drive});
  else if (robot_model == "ackermann")
    addEdgesGeneric<EdgeKinematicsCarlike, 2>(
        {2, 0, 1, 0, 2}, {params_.FollowPath.weights.weight_kinematics_nh,
                          params_.FollowPath.weights.weight_kinematics_turning_radius});

  // Kinodynamics group — velocity, dynamics, steering
  if (phase >= OptimizationPhase::Kinodynamics) {
    if (!holonomic)
      addEdgesGeneric<EdgeVelocity, 2>({2, 1, 1, 0, 2},
                                       {params_.FollowPath.weights.weight_v_max_x,
                                        params_.FollowPath.weights.weight_v_max_theta});
    else
      addEdgesGeneric<EdgeVelocityHolonomic, 3>(
          {2, 1, 1, 0, 3},
          {params_.FollowPath.weights.weight_v_max_x, params_.FollowPath.weights.weight_v_max_y,
           params_.FollowPath.weights.weight_v_max_theta});

    addEdgesGeneric<EdgeSnap, 2>({5, 4, 4, 0, 2},
                                 {params_.FollowPath.weights.weight_snap_max_x,
                                  params_.FollowPath.weights.weight_snap_max_theta});
    addEdgesGeneric<EdgeSteeringAngleGoal, 1>(
        {5, 0, 0, -1, 1}, {params_.FollowPath.weights.weight_zero_steering_angle_goal});
    addEdgesGeneric<EdgeGoalAngularVelocityZero, 1>(
        {5, 4, 0, -1, 1}, {params_.FollowPath.weights.weight_goal_angular_vel_zero});

    // Measurement edges (acceleration, steering rate, jerk)
    AddEdgesAcceleration();
    AddEdgesSteeringRate();
    AddEdgesStartSteeringAngle();
    AddEdgesJerk();

    RCLCPP_DEBUG(rclcpp::get_logger("optimal_planner"),
                 "DiscreteTEBPlanner: Added measurement edges (phase %d).",
                 static_cast<int>(phase));

    AddEdgesViaPoints();
    AddEdgesPreferRotDir();
  }

  // Efficiency group — time optimal, shortest path, smoothness
  if (phase >= OptimizationPhase::Full) {
    addEdgesGeneric<EdgeTimeOptimal, 1>({0, 1, 1, 0, 1},
                                        {params_.FollowPath.weights.weight_time_optimal});
    addEdgesGeneric<EdgeShortestPath, 1>({2, 0, 1, 0, 1},
                                         {params_.FollowPath.weights.weight_shortest_path});
    addEdgesGeneric<EdgePathSmoothness, 1>({2, 0, 1, 0, 1},
                                           {params_.FollowPath.weights.weight_path_smoothness});
  }

  optimizer_->initializeOptimization();
  return true;
}

bool DiscreteTEBPlanner::optimizeGraph(int no_inner_iterations, bool clear_after) {
  // read params
  double v_max_x = params_.FollowPath.robot.v_max_x;
  int min_samples = params_.FollowPath.trajectory.min_samples;
  bool verbose = params_.FollowPath.optimizer.verbose;

  // Robot Max Velocity is smaller than 0.01m/s. Optimizing aborted.
  if (v_max_x < 0.01) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"), "vmax too small.");
    if (clear_after)
      clearGraph();
    return false;
  }

  // TEB is empty or has too less elements. Skipping optimization.
  if (!teb_.isInit() || teb_.sizePoses() < static_cast<std::size_t>(min_samples)) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"), "teb no initialized.");
    if (clear_after)
      clearGraph();
    return false;
  }

  optimizer_->setVerbose(verbose);
  // optimizer_->initializeOptimization();

  int iter = optimizer_->optimize(no_inner_iterations);
  computeCurrentCost();

  // Optimization failed (C15: g2o returns -1 on errors, e.g. no vertices / init failure).
  if (iter <= 0) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"), "Optimization failed.");
    return false;
  }

  if (clear_after)
    clearGraph();

  return true;
}

void DiscreteTEBPlanner::clearGraph() {
  // clear optimizer states
  if (optimizer_) {
    // Detach the per-phase edges from the pooled vertices (no dangling edge refs
    // on the objects that are reused in the next phase). Note: HyperGraph::clear()
    // deletes every vertex/edge it still owns, so the vertices must be detached
    // WITHOUT deletion below (the pools reuse them on the next phase/tick).
    for (auto *v : pose_vertices_)
      v->edges().clear();
    for (auto *v : timediff_vertices_)
      v->edges().clear();
    pose_vertices_.clear();
    timediff_vertices_.clear();
    obstacle_edges_.clear();

    // Return the per-phase edges to the pool. HyperGraph::clear() would `delete`
    // every edge it still owns (each edge dtor deletes its robust kernel too), so
    // move them out of the optimizer's edge map first — pooled edges and their
    // kernels are reused on the next phase/tick.
    for (auto *e : optimizer_->edges())
      edge_pool_[std::type_index(typeid(*e))].push_back(std::unique_ptr<g2o::HyperGraph::Edge>(e));
    optimizer_->edges().clear();

    // Detach the pooled vertices without deleting them. HyperGraph::removeVertex()
    // would `delete` the vertex (verified: dtor call inside removeVertex), so clear
    // the vertex map directly instead.
    optimizer_->vertices().clear();

    // Nothing left to delete in the optimizer (vertex/edge maps are empty); this
    // resets the active sets and the index mapping. Each edge owns its robust
    // kernel: g2o's Edge dtor deletes it (verified against libg2o 2020.5: dtor
    // calls the virtual deleting dtor).
    optimizer_->clear();
  }
}

bool DiscreteTEBPlanner::hasDiverged() {
  const bool enable = params_.FollowPath.optimizer.divergence_detection_enable;
  const double max_chi2 = params_.FollowPath.optimizer.divergence_detection_max_chi_squared;
  const double max_violation_rate =
      params_.FollowPath.optimizer.divergence_detection_max_chi_violation_rate;
  const double max_path_factor =
      params_.FollowPath.optimizer.divergence_detection_max_path_length_factor;
  const double dt_ref = params_.FollowPath.trajectory.dt_ref;
  const double max_samples = params_.FollowPath.trajectory.max_samples;
  const double v_max = params_.FollowPath.robot.v_max_x;

  // S19 / C6: a non-finite band (NaN/inf from the solver) is always a failure, independent of
  // divergence_detection_enable - otherwise it reaches the ESDF query (segfault) or the twist.
  for (std::size_t i = 0; i < teb_.sizePoses(); ++i) {
    const PoseSE2 &p = teb_.pose(i);
    if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.theta())) {
      RCLCPP_WARN(rclcpp::get_logger("optimal_planner"),
                  "DiscreteTEBPlanner: non-finite band pose, treating as diverged.");
      return true;
    }
  }
  for (std::size_t i = 0; i < teb_.sizeTimeDiffs(); ++i) {
    if (!std::isfinite(teb_.timeDiff(i))) {
      RCLCPP_WARN(rclcpp::get_logger("optimal_planner"),
                  "DiscreteTEBPlanner: non-finite band dt, treating as diverged.");
      return true;
    }
  }

  if (!enable)
    return false;
  // C15: chi2 of the current graph state. The batch statistics are resized to the iteration
  // budget and only filled for the iterations that ran, so back() read a zero slot whenever LM
  // stopped early and the check never fired. Without a graph (after clearGraph) there are no
  // active edges and chi2 is 0.
  if (optimizer_->activeEdges().empty())
    return false;
  optimizer_->computeActiveErrors();
  const double chi2 = optimizer_->activeChi2();

  if (params_.FollowPath.optimizer.verbose) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"), "Current chi2: %.3f", chi2);
  }

  if (!std::isfinite(chi2) || chi2 > max_chi2) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                "DiscreteTEBPlanner: Optimizer has diverged, max_chi_2.");
    return true;
  }

  int violated_edges = 0;
  for (const auto *edge : optimizer_->activeEdges())
    if (edge->chi2() > 1.0)
      ++violated_edges;
  const double violation_rate =
      optimizer_->activeEdges().empty()
          ? 0.0
          : static_cast<double>(violated_edges) / optimizer_->activeEdges().size();

  if (violation_rate > max_violation_rate) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                "DiscreteTEBPlanner: Optimizer has diverged, violation_rate.");
    return true;
  }

  const double path_length = teb_.accumulatedDistance();
  const double max_path_length = dt_ref * max_samples * v_max * max_path_factor;
  if (path_length > max_path_length) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"),
                "DiscreteTEBPlanner: Optimizer has diverged, max_path_length.");
    return true;
  }
  return false;
}

void DiscreteTEBPlanner::computeCurrentCost() {
  if (!params_.FollowPath.optimizer.verbose) {
    return;
  }

  double total_cost = 0.0;
  std::map<std::string, double> edge_type_costs;

  for (auto edge : optimizer_->activeEdges()) {
    edge->computeError();
    double cur_cost = edge->chi2();
    total_cost += cur_cost;

    std::string edge_name = "Unknown";
    if (dynamic_cast<EdgeVelocity *>(edge) != nullptr)
      edge_name = "EdgeVelocity";
    else if (dynamic_cast<EdgeVelocityHolonomic *>(edge) != nullptr)
      edge_name = "EdgeVelocityHolonomic";
    else if (dynamic_cast<EdgeTimeOptimal *>(edge) != nullptr)
      edge_name = "EdgeTimeOptimal";
    else if (dynamic_cast<EdgeShortestPath *>(edge) != nullptr)
      edge_name = "EdgeShortestPath";
    else if (dynamic_cast<EdgePathSmoothness *>(edge) != nullptr)
      edge_name = "EdgePathSmoothness";
    else if (dynamic_cast<EdgeSnap *>(edge) != nullptr)
      edge_name = "EdgeSnap";
    else if (dynamic_cast<EdgeG3Continuity *>(edge) != nullptr)
      edge_name = "EdgeG3Continuity";
    else if (dynamic_cast<EdgeSteeringAngleGoal *>(edge) != nullptr)
      edge_name = "EdgeSteeringAngleGoal";
    else if (dynamic_cast<EdgeGoalAngularVelocityZero *>(edge) != nullptr)
      edge_name = "EdgeGoalAngularVelocityZero";
    else if (dynamic_cast<EdgeKinematicsDiffDrive *>(edge) != nullptr)
      edge_name = "EdgeKinematicsDiffDrive";
    else if (dynamic_cast<EdgeKinematicsCarlike *>(edge) != nullptr)
      edge_name = "EdgeKinematicsCarlike";
    else if (dynamic_cast<EdgeAccelerationStart *>(edge) != nullptr)
      edge_name = "EdgeAccelerationStart";
    else if (dynamic_cast<EdgeAcceleration *>(edge) != nullptr)
      edge_name = "EdgeAcceleration";
    else if (dynamic_cast<EdgeAccelerationGoal *>(edge) != nullptr)
      edge_name = "EdgeAccelerationGoal";
    else if (dynamic_cast<EdgeSteeringRateStart *>(edge) != nullptr)
      edge_name = "EdgeSteeringRateStart";
    else if (dynamic_cast<EdgeSteeringRate *>(edge) != nullptr)
      edge_name = "EdgeSteeringRate";
    else if (dynamic_cast<EdgeSteeringRateGoal *>(edge) != nullptr)
      edge_name = "EdgeSteeringRateGoal";
    else if (dynamic_cast<EdgeStartSteeringAngle *>(edge) != nullptr)
      edge_name = "EdgeStartSteeringAngle";
    else if (dynamic_cast<EdgeJerkStart *>(edge) != nullptr)
      edge_name = "EdgeJerkStart";
    else if (dynamic_cast<EdgeJerk *>(edge) != nullptr)
      edge_name = "EdgeJerk";
    else if (dynamic_cast<EdgeJerkGoal *>(edge) != nullptr)
      edge_name = "EdgeJerkGoal";
    // else if (dynamic_cast<EdgeViaPoints*>(edge) != nullptr) edge_name = "EdgeViaPoints";
    // else if (dynamic_cast<EdgeCostmapObstacle*>(edge) != nullptr) edge_name =
    // "EdgeCostmapObstacle";
    else if (dynamic_cast<EdgeESDFObstacle *>(edge) != nullptr)
      edge_name = "EdgeESDFObstacle";
    // else if (dynamic_cast<EdgePreferRotDir*>(edge) != nullptr) edge_name = "EdgePreferRotDir";

    edge_type_costs[edge_name] += cur_cost;
  }

  RCLCPP_INFO(rclcpp::get_logger("optimal_planner"), "=== Edge Cost Breakdown ===");
  RCLCPP_INFO(rclcpp::get_logger("optimal_planner"), "Total chi2: %.3f", total_cost);

  for (const auto &[name, cost] : edge_type_costs) {
    RCLCPP_INFO(rclcpp::get_logger("optimal_planner"), "  %s: %.3f (%.1f%%)", name.c_str(), cost,
                100.0 * cost / total_cost);
  }
}

void DiscreteTEBPlanner::writeBackOptimizedValues() {
  for (std::size_t i = 0; i < pose_vertices_.size(); ++i) {
    teb_.pose(i) = pose_vertices_[i]->pose();
  }
  for (std::size_t i = 0; i < timediff_vertices_.size(); ++i) {
    // C6: the dt vertex is unbounded in g2o; keep the band's time intervals positive.
    teb_.timeDiff(i) = std::max(timediff_vertices_[i]->dt(), kMinTimeDiff);
  }
}

void DiscreteTEBPlanner::updateObstacleContainer(
    costmap_converter_msgs::msg::ObstacleArrayMsg::ConstSharedPtr obstacle_array) {
  if (obstacle_array) {
    obstacles_.clear();
    for (const auto &obs : obstacle_array->obstacles) {
      if (obs.polygon.points.empty())
        continue;
      std::vector<Eigen::Vector2d> polygon;
      polygon.reserve(obs.polygon.points.size());
      for (const auto &pt : obs.polygon.points)
        polygon.emplace_back(pt.x, pt.y);
      obstacles_.push_back({polygon, obs.radius});
    }
  } else
    extractObstacles();
}

void DiscreteTEBPlanner::AddTEBVertices() {
  pose_vertices_.clear();
  timediff_vertices_.clear();

  // Grow the vertex pools on demand (band sizes are stable across ticks, so this
  // typically happens once); pooled vertices are reused instead of `new`ed per
  // phase — the dominant allocation churn of the graph build. Note: resize() on a
  // unique_ptr vector would only create null pointers, so grow via push_back.
  const std::size_t n = teb_.sizePoses();
  if (n > 0) {
    while (pose_vertex_pool_.size() < n)
      pose_vertex_pool_.push_back(std::make_unique<VertexPose>());
    while (timediff_vertex_pool_.size() < n - 1)
      timediff_vertex_pool_.push_back(std::make_unique<VertexTimeDiff>());
  }

  // obstacles_per_vertex_.resize(teb_.sizePoses());

  unsigned int id_counter = 0;

  for (std::size_t i = 0; i < n; ++i) {
    // Start (i==0) und Goal (i==last) fixieren
    const bool fixed = (i == 0) || ((i == n - 1) && final_goal_);

    // Pose-Vertex aus der Pool wiederverwenden
    VertexPose *pose_vtx = pose_vertex_pool_[i].get();
    pose_vtx->setEstimate(teb_.pose(i));
    pose_vtx->setFixed(fixed);
    pose_vtx->setId(id_counter++);
    optimizer_->addVertex(pose_vtx);
    pose_vertices_.push_back(pose_vtx);

    // TimeDiff-Vertex erstellen (N-1 Stück)
    if (i < n - 1) {
      VertexTimeDiff *dt_vtx = timediff_vertex_pool_[i].get();
      dt_vtx->setEstimate(teb_.timeDiff(i));
      dt_vtx->setFixed(false);
      dt_vtx->setId(id_counter++);
      optimizer_->addVertex(dt_vtx);
      timediff_vertices_.push_back(dt_vtx);
    }

    // obstacles_per_vertex_[i].clear();
    // obstacles_per_vertex_[i].reserve(obstacles_->size());
  }
}

// Start: 3 Vertex (2 Pose + 1 Time), first 2 poses, 2 weights, 2D, setInitialVelocity
// All:   5 Vertex (3 Pose + 2 Time), All poses-2, 2 weights, 2D
// Goal:  3 Vertex (2 Pose + 1 Time), last 2 poses, 2 weights, 2D, setGoalVelocity
// holonomic -> Start: 3 Vertex (2 Pose + 1 Time), first 2 poses, 3 weights, 3D, setInitialVelocity
// holonomic -> All:   5 Vertex (3 Pose + 2 Time), All poses -2, 3 weights, 3D
// holonomic -> Goal:  3 Vertex (2 Pose + 1 Time), last 2 poses, 3 weights, 3D, setGoalVelocity
void DiscreteTEBPlanner::AddEdgesAcceleration() {
  const bool holonomic = params_.FollowPath.robot.v_max_y > 0;
  const double weight_x = params_.FollowPath.weights.weight_a_max_x;
  const double weight_y = params_.FollowPath.weights.weight_a_max_y;
  const double weight_theta = params_.FollowPath.weights.weight_a_max_theta;

  if (!holonomic)  // non-holonomic robot
  {
    if (weight_x == 0 && weight_theta == 0)
      return;  // if weight equals zero skip adding edges!

    int n = teb_.sizePoses();
    Eigen::Matrix<double, 2, 2> information;
    information.fill(0);
    information(0, 0) = weight_x;
    information(1, 1) = weight_theta;

    // check if an initial velocity should be taken into accound
    if (vel_start_.first) {
      auto *acceleration_edge = acquireEdge<EdgeAccelerationStart>();
      acceleration_edge->setVertex(0, pose_vertices_[0]);
      acceleration_edge->setVertex(1, pose_vertices_[1]);
      acceleration_edge->setVertex(2, timediff_vertices_[0]);
      acceleration_edge->setInitialVelocity(vel_start_.second);
      acceleration_edge->setInformation(information);
      acceleration_edge->setTebConfig(params_);
      optimizer_->addEdge(acceleration_edge);
    }

    // now add the usual acceleration edge for each tuple of three teb poses
    for (int i = 0; i < n - 2; ++i) {
      auto *acceleration_edge = acquireEdge<EdgeAcceleration>();
      acceleration_edge->setVertex(0, pose_vertices_[i]);
      acceleration_edge->setVertex(1, pose_vertices_[i + 1]);
      acceleration_edge->setVertex(2, pose_vertices_[i + 2]);
      acceleration_edge->setVertex(3, timediff_vertices_[i]);
      acceleration_edge->setVertex(4, timediff_vertices_[i + 1]);
      acceleration_edge->setInformation(information);
      acceleration_edge->setTebConfig(params_);
      optimizer_->addEdge(acceleration_edge);
    }

    // check if a goal velocity should be taken into accound
    if (vel_goal_.first) {
      auto *acceleration_edge = acquireEdge<EdgeAccelerationGoal>();
      acceleration_edge->setVertex(0, pose_vertices_[n - 2]);
      acceleration_edge->setVertex(1, pose_vertices_[n - 1]);
      acceleration_edge->setVertex(2, timediff_vertices_[teb_.sizeTimeDiffs() - 1]);
      acceleration_edge->setGoalVelocity(vel_goal_.second);
      acceleration_edge->setInformation(information);
      acceleration_edge->setTebConfig(params_);
      optimizer_->addEdge(acceleration_edge);
    }
  } else  // holonomic robot
  {
    if (weight_x == 0 && weight_y == 0 && weight_theta == 0)
      return;  // if weight equals zero skip adding edges!

    int n = teb_.sizePoses();
    Eigen::Matrix<double, 3, 3> information;
    information.fill(0);
    information(0, 0) = weight_x;
    information(1, 1) = weight_y;
    information(2, 2) = weight_theta;
    // check if an initial velocity should be taken into accound
    if (vel_start_.first) {
      auto *acceleration_edge = acquireEdge<EdgeAccelerationHolonomicStart>();
      acceleration_edge->setVertex(0, pose_vertices_[0]);
      acceleration_edge->setVertex(1, pose_vertices_[1]);
      acceleration_edge->setVertex(2, timediff_vertices_[0]);
      acceleration_edge->setInitialVelocity(vel_start_.second);
      acceleration_edge->setInformation(information);
      acceleration_edge->setTebConfig(params_);
      optimizer_->addEdge(acceleration_edge);
    }
    // now add the usual acceleration edge for each tuple of three teb poses
    for (int i = 0; i < n - 2; ++i) {
      auto *acceleration_edge = acquireEdge<EdgeAccelerationHolonomic>();
      acceleration_edge->setVertex(0, pose_vertices_[i]);
      acceleration_edge->setVertex(1, pose_vertices_[i + 1]);
      acceleration_edge->setVertex(2, pose_vertices_[i + 2]);
      acceleration_edge->setVertex(3, timediff_vertices_[i]);
      acceleration_edge->setVertex(4, timediff_vertices_[i + 1]);
      acceleration_edge->setInformation(information);
      acceleration_edge->setTebConfig(params_);
      optimizer_->addEdge(acceleration_edge);
    }
    // check if a goal velocity should be taken into accound
    if (vel_goal_.first) {
      auto *acceleration_edge = acquireEdge<EdgeAccelerationHolonomicGoal>();
      acceleration_edge->setVertex(0, pose_vertices_[n - 2]);
      acceleration_edge->setVertex(1, pose_vertices_[n - 1]);
      acceleration_edge->setVertex(2, timediff_vertices_[teb_.sizeTimeDiffs() - 1]);
      acceleration_edge->setGoalVelocity(vel_goal_.second);
      acceleration_edge->setInformation(information);
      acceleration_edge->setTebConfig(params_);
      optimizer_->addEdge(acceleration_edge);
    }
  }
}

void DiscreteTEBPlanner::AddEdgesJerk() {
  const double weight_x = params_.FollowPath.weights.weight_jerk_max_x;
  const double weight_theta = params_.FollowPath.weights.weight_jerk_max_theta;

  if (weight_x == 0 && weight_theta == 0)
    return;  // if weight equals zero skip adding edges!

  int n = teb_.sizePoses();

  // We need at least 4 poses
  if (n < 4)
    return;

  Eigen::Matrix<double, 2, 2> information;
  information.fill(0);
  information(0, 0) = weight_x;
  information(1, 1) = weight_theta;

  // check if an initial velocity should be taken into accound
  if (vel_start_.first) {
    auto *jerk_edge = acquireEdge<EdgeJerkStart>();
    jerk_edge->setVertex(0, pose_vertices_[0]);
    jerk_edge->setVertex(1, pose_vertices_[1]);
    jerk_edge->setVertex(2, pose_vertices_[2]);
    jerk_edge->setVertex(3, timediff_vertices_[0]);
    jerk_edge->setVertex(4, timediff_vertices_[1]);
    jerk_edge->setInitialVelocity(vel_start_.second);
    jerk_edge->setInformation(information);
    jerk_edge->setTebConfig(params_);
    optimizer_->addEdge(jerk_edge);
  }
  // now add the usual jerk edge for each tuple of three teb poses
  for (int i = 0; i < n - 3; ++i) {
    auto *jerk_edge = acquireEdge<EdgeJerk>();
    jerk_edge->setVertex(0, pose_vertices_[i]);
    jerk_edge->setVertex(1, pose_vertices_[i + 1]);
    jerk_edge->setVertex(2, pose_vertices_[i + 2]);
    jerk_edge->setVertex(3, pose_vertices_[i + 3]);
    jerk_edge->setVertex(4, timediff_vertices_[i]);
    jerk_edge->setVertex(5, timediff_vertices_[i + 1]);
    jerk_edge->setVertex(6, timediff_vertices_[i + 2]);
    jerk_edge->setInformation(information);
    jerk_edge->setTebConfig(params_);
    optimizer_->addEdge(jerk_edge);
  }
  // check if a goal velocity should be taken into accound
  if (vel_goal_.first) {
    auto *jerk_edge = acquireEdge<EdgeJerkGoal>();
    jerk_edge->setVertex(0, pose_vertices_[n - 3]);
    jerk_edge->setVertex(1, pose_vertices_[n - 2]);
    jerk_edge->setVertex(2, pose_vertices_[n - 1]);
    jerk_edge->setVertex(3, timediff_vertices_[teb_.sizeTimeDiffs() - 2]);
    jerk_edge->setVertex(4, timediff_vertices_[teb_.sizeTimeDiffs() - 1]);
    jerk_edge->setGoalVelocity(vel_goal_.second);
    jerk_edge->setInformation(information);
    jerk_edge->setTebConfig(params_);
    optimizer_->addEdge(jerk_edge);
  }
}

// Start: 3 Vertex (2 Pose + 1 Time), first 2 poses, 1 weights, 1D, setInitialSteeringAngle
// All:   5 Vertex (3 Pose + 2 Time), All poses -2, 1 weights, 1D
// Goal:  3 Vertex (2 Pose + 1 Time), last 2 poses, 1 weights, 1D, setGoalSteeringAngle
void DiscreteTEBPlanner::AddEdgesSteeringRate() {
  const double weight = params_.FollowPath.weights.weight_max_steering_rate;
  if (weight == 0)
    return;  // if weight equals zero skip adding edges!
  // create edge for satisfiying kinematic constraints
  Eigen::Matrix<double, 1, 1> information_steering_rate;
  information_steering_rate(0, 0) = weight;
  int n = teb_.sizePoses();
  // check if an initial velocity should be taken into accound (we apply the same for the steering
  // rate)
  if (vel_start_.first) {
    auto *steering_rate_edge = acquireEdge<EdgeSteeringRateStart>();
    steering_rate_edge->setVertex(0, pose_vertices_[0]);
    steering_rate_edge->setVertex(1, pose_vertices_[1]);
    steering_rate_edge->setVertex(2, timediff_vertices_[0]);
    steering_rate_edge->setInitialSteeringAngle(ackermann_feedback_.steering_angle);
    steering_rate_edge->setInformation(information_steering_rate);
    steering_rate_edge->setTebConfig(params_);
    optimizer_->addEdge(steering_rate_edge);
  }
  for (int i = 0; i < n - 2; i++)  // ignore twiced start only
  {
    auto *steering_rate_edge = acquireEdge<EdgeSteeringRate>();
    steering_rate_edge->setVertex(0, pose_vertices_[i]);
    steering_rate_edge->setVertex(1, pose_vertices_[i + 1]);
    steering_rate_edge->setVertex(2, pose_vertices_[i + 2]);
    steering_rate_edge->setVertex(3, timediff_vertices_[i]);
    steering_rate_edge->setVertex(4, timediff_vertices_[i + 1]);
    steering_rate_edge->setInformation(information_steering_rate);
    steering_rate_edge->setTebConfig(params_);
    optimizer_->addEdge(steering_rate_edge);
  }
  // check if a goal velocity should be taken into accound (we apply the same for the steering
  // rate)
  if (vel_goal_.first) {
    auto *steering_rate_edge = acquireEdge<EdgeSteeringRateGoal>();
    steering_rate_edge->setVertex(0, pose_vertices_[n - 2]);
    steering_rate_edge->setVertex(1, pose_vertices_[n - 1]);
    steering_rate_edge->setVertex(2, timediff_vertices_[teb_.sizeTimeDiffs() - 1]);
    steering_rate_edge->setGoalSteeringAngle(0.0);
    steering_rate_edge->setInformation(information_steering_rate);
    steering_rate_edge->setTebConfig(params_);
    optimizer_->addEdge(steering_rate_edge);
  }
}

// 5 Vertex (3 Pose + 2 Time), first 3 poses, 1 weights, 2D, setInitialSteeringAngle
void DiscreteTEBPlanner::AddEdgesStartSteeringAngle() {
  const double weight = params_.FollowPath.weights.weight_start_steering_angle;
  if (weight == 0)
    return;  // if weight equals zero skip adding edges!

  // We need at least 3 poses
  if (teb_.sizePoses() < 3)
    return;

  // Create the information matrix (weight).
  // Since our error is 2D, the information matrix is 2x2.
  Eigen::Matrix<double, 2, 2> information = Eigen::Matrix<double, 2, 2>::Identity() * weight;
  auto *start_edge = acquireEdge<EdgeStartSteeringAngle>();
  start_edge->setVertex(0, pose_vertices_[0]);
  start_edge->setVertex(1, pose_vertices_[1]);
  start_edge->setVertex(2, pose_vertices_[2]);
  start_edge->setVertex(3, timediff_vertices_[0]);
  start_edge->setVertex(4, timediff_vertices_[1]);
  start_edge->setInitialSteeringAngle(ackermann_feedback_.steering_angle);
  start_edge->setInformation(information);
  start_edge->setTebConfig(params_);
  optimizer_->addEdge(start_edge);
}

void DiscreteTEBPlanner::extractObstacles() {
  obstacles_.clear();
  auto *costmap = costmap_ros_->getCostmap();

  // Nur LETHAL-Zellen → Punkt-Obstacles
  for (unsigned int mx = 0; mx < costmap->getSizeInCellsX(); ++mx) {
    for (unsigned int my = 0; my < costmap->getSizeInCellsY(); ++my) {
      if (costmap->getCost(mx, my) >= nav2_costmap_2d::LETHAL_OBSTACLE) {
        double wx, wy;
        costmap->mapToWorld(mx, my, wx, wy);
        obstacles_.push_back({{Eigen::Vector2d(wx, wy)}, 0.0});
      }
    }
  }
}

void DiscreteTEBPlanner::AddEdgesObstacles() {
  const double weight_obstacle = params_.FollowPath.weights.weight_obstacle;
  const double weight_inflation = params_.FollowPath.weights.weight_inflation;
  const double min_dist = params_.FollowPath.obstacles.min_obstacle_dist;
  const double cutoff_buffer = params_.FollowPath.obstacles.cutoff_dist;
  const auto &raw_fp = costmap_ros_->getRobotFootprint();
  const double circum_radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius();
  double cutoff = circum_radius + min_dist + cutoff_buffer;

  if (weight_obstacle == 0.0 && weight_inflation == 0.0)
    return;

  Eigen::Matrix<double, 2, 2> information;
  information.fill(0);
  information(0, 0) = weight_obstacle * weight_multiplier_;
  information(1, 1) = weight_inflation;

  for (std::size_t i = 0; i < teb_.sizePoses(); ++i) {
    const Eigen::Vector2d pose_pos = teb_.pose(i).position();

    for (const auto &obs : obstacles_) {
      // Obstacle (grober Vorfilter), check closest polygon point
      double rough_dist = std::numeric_limits<double>::max();
      for (const auto &pt : obs.polygon) {
        if (rough_dist > (pose_pos - pt).norm())
          rough_dist = (pose_pos - pt).norm();
      }
      if (rough_dist > cutoff)
        continue;  // zu weit weg → skip

      auto *e = new EdgeCostmapObstacle();
      e->setVertex(0, pose_vertices_[i]);
      e->setObstacle(obs);
      e->setFootprint(raw_fp);
      e->setInformation(information);
      e->setTebConfig(params_);
      optimizer_->addEdge(e);
    }
  }
}

void DiscreteTEBPlanner::addEdgesESDFObstacles() {
  const double weight_obstacle = params_.FollowPath.weights.weight_obstacle;
  const double weight_inflation = params_.FollowPath.weights.weight_inflation;

  if (weight_obstacle == 0.0 && weight_inflation == 0.0)
    return;

  const double min_dist = params_.FollowPath.obstacles.min_obstacle_dist;
  const double cutoff_buffer = params_.FollowPath.obstacles.cutoff_dist;
  // Circumscribed radius of the footprint's circle model (max over circles of
  // |offset| + radius). Computed locally instead of via costmap_ros_ so the
  // ESDF path is testable without a configured costmap.
  double circum_radius = 0.0;
  for (const auto &c : footprint_.circles())
    circum_radius = std::max(circum_radius, c.offset.norm() + c.radius);
  double cutoff = circum_radius + min_dist + cutoff_buffer;
  const double cull_margin = std::max(0.0, params_.FollowPath.trajectory.max_seg_length);

  const int n_circles = static_cast<int>(footprint_.circles().size());
  const int dim = n_circles + 1;

  // Information matrix — dynamisch, zur Laufzeit aufgebaut
  Eigen::MatrixXd information = Eigen::MatrixXd::Zero(dim, dim);
  for (int i = 0; i < n_circles; ++i)
    information(i, i) = weight_obstacle * weight_multiplier_;
  information(dim - 1, dim - 1) = weight_inflation;

  // Tail exclusion: poses within s_excl [m] of the band end cannot bend around obstacles
  // (goal/anchor is fixed, too few free poses left to develop a curve). Derived from the
  // dynamics radius (v_max_x / max_vel_theta), floored by footprint size + clearance.
  const double v_max_x = params_.FollowPath.robot.v_max_x;
  const double w_max = params_.FollowPath.robot.v_max_theta;
  const double s_excl = std::max(2.0 * v_max_x / std::max(w_max, 1e-6), circum_radius + min_dist);
  const double total_arc = teb_.accumulatedDistance();
  double arc = 0.0;

  if (teb_.sizePoses() < 3)
    return;  // S16: no interior poses (and sizePoses() - 1 would underflow on an empty band)
  for (std::size_t i = 1; i < teb_.sizePoses() - 1; ++i) {
    const Eigen::Vector2d &pos = teb_.pose(i).position();
    arc += (pos - teb_.pose(i - 1).position()).norm();
    if ((total_arc - arc < s_excl) && !final_goal_)
      break;  // tail: not enough track left to bend around obstacles

    // Skip far obstacles. C7: culling is decided once per phase, so keep a margin of one
    // segment length - a pose that moves towards an obstacle during the phase still has its edge.
    const double dist = esdf_->queryDistance(pos.x(), pos.y());
    if (dist > cutoff + cull_margin)
      continue;

    auto *e = acquireEdge<EdgeESDFObstacle>();
    e->resize(n_circles);  // ← setzt _dimension vor addEdge
    e->setVertex(0, pose_vertices_[i]);
    e->setObstacle(*esdf_);
    e->setFootprint(footprint_);
    e->setTebConfig(params_);
    e->setInformation(information);
    // Kernel is owned by the edge: g2o's OptimizableGraph::Edge::~Edge() DELETES
    // its robust kernel (verified in libg2o 2020.5: dtor calls the virtual
    // deleting dtor -> operator delete). Each pooled edge carries its own kernel
    // (created in the constructor), so pooled edges never share kernels.
    optimizer_->addEdge(e);
    obstacle_edges_.push_back(e);
  }
}

void DiscreteTEBPlanner::updateObstacleEdgeWeights() {
  const double w = params_.FollowPath.weights.weight_obstacle * weight_multiplier_;
  for (auto *e : obstacle_edges_) {
    auto info = e->information();
    // rows 0..n_circles-1: obstacle (scaled); last row: inflation (not ramped)
    for (int r = 0; r + 1 < static_cast<int>(info.rows()); ++r)
      info(r, r) = w;
    e->setInformation(info);
  }
}

void DiscreteTEBPlanner::AddEdgesViaPoints() {}
void DiscreteTEBPlanner::AddEdgesPreferRotDir() {}

template <typename EdgeType, int InfoDim, typename... Args>
void DiscreteTEBPlanner::addEdgesGeneric(const EdgeDescriptor &desc,
                                         const std::array<double, InfoDim> &weights,
                                         Args &&...args) {
  // Skip the edge only if every dimension is disabled. A zero weight in a
  // single dimension must not drop the other (active) dimensions: g2o simply
  // leaves that row unconstrained via the zero diagonal information entry.
  bool all_weights_zero = true;
  for (double w : weights) {
    if (w != 0.0) {
      all_weights_zero = false;
      break;
    }
  }
  if (all_weights_zero)
    return;

  const int n = static_cast<int>(teb_.sizePoses());

  if ((desc.num_poses && (n < desc.num_poses)) ||
      (desc.num_timediffs && (n - 1 < desc.num_timediffs)))
    return;

  // Iterationsbereich bestimmen
  int start_i, end_i;
  if (desc.offset >= 0) {
    // Von vorne: z.B. TimeOptimal, Jerk, StartSteering
    start_i = desc.offset;
    end_i = (desc.stride == 0) ? start_i + 1       // einmalig (Start/Goal-Edges)
                               : n - desc.stride;  // alle - stride
  } else {
    // Von hinten
    if (desc.stride == 0) {
      // Einmalig: genau die letzten num_poses Posen
      start_i = n - desc.num_poses;  // 5-5=0 ✓
      end_i = start_i + 1;           // 1 ✓
    } else {
      // Sliding bis vor das Ende
      start_i = 0;
      end_i = n - desc.num_poses - std::abs(desc.offset) + 1;
    }
  }
  // Information-Matrix aufbauen (identical for every edge instance)
  Eigen::Matrix<double, InfoDim, InfoDim> info = Eigen::Matrix<double, InfoDim, InfoDim>::Zero();
  for (int d = 0; d < InfoDim; ++d)
    info(d, d) = weights[d];

  for (int i = start_i; i < end_i; ++i) {
    auto *e = acquireEdge<EdgeType>();
    // Pose-Vertices setzen
    for (int p = 0; p < desc.num_poses; ++p)
      e->setVertex(p, pose_vertices_[i + p]);

    // TimeDiff-Vertices setzen (nach den Pose-Vertices)
    for (int t = 0; t < desc.num_timediffs; ++t)
      e->setVertex(desc.num_poses + t, timediff_vertices_[i + t]);

    e->setInformation(info);
    e->setTebConfig(params_);
    optimizer_->addEdge(e);
  }
}

}  // namespace nav2_teb_controller
