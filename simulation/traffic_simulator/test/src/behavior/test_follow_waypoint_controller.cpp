// Copyright 2015 TIER IV, Inc. All rights reserved.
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

#include <gtest/gtest.h>

#include <traffic_simulator/behavior/follow_waypoint_controller.hpp>

namespace
{
auto makeBehaviorParameter() -> traffic_simulator_msgs::msg::BehaviorParameter
{
  traffic_simulator_msgs::msg::BehaviorParameter behavior_parameter;
  behavior_parameter.dynamic_constraints.max_speed = 50.0;
  behavior_parameter.dynamic_constraints.max_acceleration = 10.0;
  behavior_parameter.dynamic_constraints.max_acceleration_rate = 3.0;
  behavior_parameter.dynamic_constraints.max_deceleration = 10.0;
  behavior_parameter.dynamic_constraints.max_deceleration_rate = 3.0;
  return behavior_parameter;
}

auto atRest() -> traffic_simulator_msgs::msg::EntityStatus
{
  traffic_simulator_msgs::msg::EntityStatus entity_status;
  entity_status.action_status.twist.linear.x = 0.0;
  entity_status.action_status.accel.linear.x = 0.0;
  return entity_status;
}

const auto unused_update = [](
                             const traffic_simulator_msgs::msg::EntityStatus & entity_status,
                             const geometry_msgs::msg::Vector3 &) { return entity_status; };

const auto unused_distance =
  [](const geometry_msgs::msg::Point &, const geometry_msgs::msg::Point &) { return 0.0; };
}  // namespace

/**
 * @note An entity at rest on its timed waypoint, with time to spare, stays at rest. Every
 * acceleration candidate overshoots the waypoint, so the time rounded to full steps is negative
 * for each; it must count as zero steps, not wrap around as a std::size_t (which made the
 * candidate look about 9.2e17 s late and the controller return its maximum acceleration).
 */
TEST(FollowWaypointController, atRestOnItsWaypointDoesNotAccelerate)
{
  const traffic_simulator::follow_trajectory::FollowWaypointController controller(
    makeBehaviorParameter(), 0.05, false);
  for (const auto remaining_time : {1.0, 0.8, 0.6, 0.4, 0.2}) {
    EXPECT_LT(
      controller.getAcceleration(remaining_time, 0.0, atRest(), unused_update, unused_distance),
      0.15)
      << "remaining time " << remaining_time;
  }
}
