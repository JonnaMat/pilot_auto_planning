// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// bench diagnostic: wall-clock time of each step of the planning tick. Process-wide table (one
// planner per process, ticks on one thread), reset at the start of each tick and published by the
// node after the tick as ~/debug/step/<name>_ms. Fixed-size arrays and steady_clock only: no
// allocation, no effect on the planner's outputs.

#ifndef AUTOWARE__ML_PLANNER__UTILS__STEP_TIMING_HPP_
#define AUTOWARE__ML_PLANNER__UTILS__STEP_TIMING_HPP_

#include <array>
#include <chrono>
#include <cstddef>

namespace autoware::ml_planner::step_timing
{
enum class Step : std::size_t {
  // node (ml_planner_node.cpp on_timer)
  tick = 0,
  take_data,
  update_buffer,
  create_input_data,
  start_override,
  debug_markers,
  traffic_light_route,
  count_valid,
  normalize,
  inference,
  create_planner_output,
  publish_outputs,
  publish_debug,
  planning_factor,
  diagnostics,
  // core create_input_data and input_builder create_input_data_map
  in_ego_history,
  in_select_agents,
  in_neighbor_sequence,
  in_lanes,
  in_lane_traffic_light,
  in_route,
  in_route_traffic_light,
  in_intersection_area,
  in_stop_lines,
  in_road_borders,
  in_goal_shape_turn,
  in_replicate_for_batch,
  in_initial_noise,
  // core create_planner_output (summed over the batch)
  post_denormalize,
  post_parse_predictions,
  post_ego_trajectory,
  post_road_border_avoidance,
  post_optimize,
  opt_acados_solve,
  post_stop_point_fixing,
  post_turn_indicator_candidates,
  post_predicted_objects,
  count
};

inline constexpr std::size_t num_steps = static_cast<std::size_t>(Step::count);

inline constexpr std::array<const char *, num_steps> step_names{
  "tick",
  "take_data",
  "update_buffer",
  "create_input_data",
  "start_override",
  "debug_markers",
  "traffic_light_route",
  "count_valid",
  "normalize",
  "inference",
  "create_planner_output",
  "publish_outputs",
  "publish_debug",
  "planning_factor",
  "diagnostics",
  "in_ego_history",
  "in_select_agents",
  "in_neighbor_sequence",
  "in_lanes",
  "in_lane_traffic_light",
  "in_route",
  "in_route_traffic_light",
  "in_intersection_area",
  "in_stop_lines",
  "in_road_borders",
  "in_goal_shape_turn",
  "in_replicate_for_batch",
  "in_initial_noise",
  "post_denormalize",
  "post_parse_predictions",
  "post_ego_trajectory",
  "post_road_border_avoidance",
  "post_optimize",
  "opt_acados_solve",
  "post_stop_point_fixing",
  "post_turn_indicator_candidates",
  "post_predicted_objects",
};
static_assert(step_names[num_steps - 1] != nullptr, "step_names must name every Step");

using Clock = std::chrono::steady_clock;

struct Table
{
  std::array<double, num_steps> ms{};
  std::array<bool, num_steps> hit{};
  void reset() noexcept
  {
    ms.fill(0.0);
    hit.fill(false);
  }
};

inline Table & table() noexcept
{
  static Table t;
  return t;
}

inline Clock::time_point now() noexcept
{
  return Clock::now();
}

// Adds the time since t0 to the step (steps run more than once per tick, e.g. per batch, sum).
inline void add(const Step step, const Clock::time_point t0) noexcept
{
  const auto i = static_cast<std::size_t>(step);
  auto & t = table();
  t.ms[i] += std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  t.hit[i] = true;
}

class Scope
{
public:
  explicit Scope(const Step step) noexcept : step_(step), t0_(Clock::now()) {}
  ~Scope() { add(step_, t0_); }
  Scope(const Scope &) = delete;
  Scope & operator=(const Scope &) = delete;

private:
  Step step_;
  Clock::time_point t0_;
};

}  // namespace autoware::ml_planner::step_timing

#endif  // AUTOWARE__ML_PLANNER__UTILS__STEP_TIMING_HPP_
