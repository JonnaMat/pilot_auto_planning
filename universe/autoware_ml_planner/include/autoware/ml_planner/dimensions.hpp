// Copyright 2025 TIER IV, Inc.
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

#ifndef AUTOWARE__ML_PLANNER__DIMENSIONS_HPP_
#define AUTOWARE__ML_PLANNER__DIMENSIONS_HPP_

#include <t4scene_ml_planner/dimensions.hpp>

namespace autoware::ml_planner
{
using t4scene::ml_planner::AGENT_LABEL_SHAPE;
using t4scene::ml_planner::AGENT_SHAPE_SHAPE;
using t4scene::ml_planner::EGO_AGENT_PAST_IDX_VELOCITY;
using t4scene::ml_planner::EGO_HISTORY_SHAPE;
using t4scene::ml_planner::EGO_SHAPE_SHAPE;
using t4scene::ml_planner::GOAL_POSE_SHAPE;
using t4scene::ml_planner::HISTORY_WINDOW_S;
using t4scene::ml_planner::INITIAL_NOISE_SHAPE;
using t4scene::ml_planner::INTERSECTION_AREA_SHAPE;
using t4scene::ml_planner::LANE_TRAFFIC_LIGHT_FUTURE_SHAPE;
using t4scene::ml_planner::LANE_TRAFFIC_LIGHT_PAST_SHAPE;
using t4scene::ml_planner::LANE_TYPES_SHAPE;
using t4scene::ml_planner::LANES_SHAPE;
using t4scene::ml_planner::LANES_SPEED_LIMIT_SHAPE;
using t4scene::ml_planner::LB_X;
using t4scene::ml_planner::LB_Y;
using t4scene::ml_planner::MAX_NUM_AGENTS;
using t4scene::ml_planner::MAX_NUM_NEIGHBORS;
using t4scene::ml_planner::NEIGHBOR_SHAPE;
using t4scene::ml_planner::NUM_ROUTE_WAYPOINTS;
using t4scene::ml_planner::NUM_SEGMENTS_IN_ROUTE;
using t4scene::ml_planner::OUTPUT_SHAPE;
using t4scene::ml_planner::OUTPUT_T;
using t4scene::ml_planner::POSE_DIM;
using t4scene::ml_planner::POSITION_SCALE;
using t4scene::ml_planner::RB_X;
using t4scene::ml_planner::RB_Y;
using t4scene::ml_planner::ROAD_BORDERS_SHAPE;
using t4scene::ml_planner::ROUTE_WAYPOINTS_SHAPE;
using t4scene::ml_planner::STOP_LINES_SHAPE;
using t4scene::ml_planner::TURN_INDICATOR_LOGIT_SHAPE;
using t4scene::ml_planner::TURN_INDICATOR_OUTPUT_DIM;
using t4scene::ml_planner::TURN_INDICATOR_OUTPUT_DISABLE;
using t4scene::ml_planner::TURN_INDICATOR_OUTPUT_ENABLE_LEFT;
using t4scene::ml_planner::TURN_INDICATORS_SHAPE;
using t4scene::ml_planner::X;
using t4scene::ml_planner::Y;
}  // namespace autoware::ml_planner

#endif  // AUTOWARE__ML_PLANNER__DIMENSIONS_HPP_
