# Offline closed-loop tests (Phase 0)

`test_closed_loop` runs the controller pipeline of `TEBController::computeVelocityCommands`
(`PathHandler` → `DiscreteTEBPlanner` → `checkFeasibility` → `FeedForwardController`) against a
plant model on simulated time. No ROS graph, no TF tree, no Gazebo; deterministic, < 1 s for all
scenarios. Part of `make test`.

## Pieces (`harness.hpp`)

| Piece | What it does |
|---|---|
| `TricyclePlant` | 360° steered drive wheel, same atan2 convention as `convertTwistToAckermann`; wheel angle with first-order lag `steer_tau` and rate limit `steer_rate`; wheel speed applied directly |
| `World` | `Costmap2D` (24 × 24 m, 5 cm) with lethal rectangles |
| oracle | `World::clearance`: exact distance footprint circles ↔ lethal cell squares at the **true** pose (independent of the ESDF) |
| `PlanBuilder` | Hybrid-A*-like global plans (straights + arcs, tangent headings) |
| `runScenario` | 20 Hz loop, ESDF rebuilt at `costmap_converter_rate`, metrics + per-tick CSV |

The control step inside `runScenario` mirrors `computeVelocityCommands` — keep them in sync until the `ControlCore`
extraction (work plan 04 / D10) lets the harness call the real step.

## Scenarios (shipped `config/teb_controller_params.yaml`)

| Scenario | Checks |
|---|---|
| `straight_4m` | baseline precision |
| `curve_r3` | tracking a R = 3 m quarter circle with steering lag |
| `long_horizon_9m` | plan longer than `max_global_plan_lookahead_dist` |
| `docking_corridor` | 0.25 m free each side, dock wall 0.3 m ahead of the footprint |
| `turnaround_180` / `_wheel025` | 180° goal with a turnaround plan; wheel 0.5 / 0.25 rad/s |

Pass: goal within 0.03 m / 0.03 rad (shipped Nav2 goal checker), oracle clearance ≥ 0, no
planner failures, finite commands, ≤ 6 ω sign changes. `ClosedLoopHarness.Deterministic` runs a
scenario twice and compares.

## Outputs

- `closed_loop_metrics.csv` (test working dir, appended per run) — one row per scenario
- `closed_loop_<scenario>.csv` — per tick: t, pose, wheel angle, v, ω, command, band size, clearance
- `baselines/phase0.csv` — Phase-0 numbers (2026-12-29). Compare after changes; regressions are
  not gated automatically yet.

## Assumptions

- Plant wheel actuator 0.5 rad/s (and 0.25 rad/s variant), lag 0.05 s — replace with measured
  values of the real robot when available.
- Static world; ESDF cadence as in the controller. No odometry noise / latency yet.
