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

#ifndef TRAFFIC_SIMULATOR__ENTITY__SIMULATOR_DRIVEN_VEHICLE_ENTITY_HPP_
#define TRAFFIC_SIMULATOR__ENTITY__SIMULATOR_DRIVEN_VEHICLE_ENTITY_HPP_

#include <geometry_msgs/msg/pose.hpp>
#include <optional>
#include <string>
#include <traffic_simulator/entity/vehicle_entity.hpp>
#include <vector>

namespace traffic_simulator
{
namespace entity
{
/**
 * A vehicle the simulator side drives, not traffic_simulator: controller "simulator_autopilot"
 * (the simulator's own driver; for CARLA, Traffic Manager) or "agent" (an autopilot that
 * registered with the simulator side under the entity's name, e.g. a full Autoware reached
 * through the agent relay). The two differ only in what the simulator does with the entity;
 * here they are the same. traffic_simulator does not move it: it runs no behavior, adopts
 * the pose the simulator returns in UpdateEntityStatus (as for every non-ego entity), and
 * turns the scenario's goal, route and absolute speed requests into GoalUpdates, which
 * API::updateFrame sends to the simulator as UpdateEntityGoal before the frame's
 * UpdateEntityStatus. Requests the simulator's driver cannot honor (lane changes, relative
 * speeds, trajectories) are semantic errors, not silently ignored.
 *
 * Controller "model" (scensim 092 K13): a behaviour model run beside the scenario commands the
 * vehicle, and the simulator integrates its commands. Nothing of the scenario reaches it: goal,
 * route and speed requests are semantic errors too, as for SimulatorDrivenPedestrianEntity.
 */
class SimulatorDrivenVehicleEntity : public VehicleEntity
{
public:
  struct GoalUpdate
  {
    std::vector<geometry_msgs::msg::Pose> waypoints;  // empty: route unchanged (or cleared)
    bool clear = false;                               // drop the route
    std::optional<double> target_speed;               // absolute [m/s]
  };

  static auto behaviorName() noexcept -> const std::string &
  {
    static const std::string name = "simulator_autopilot";
    return name;
  }

  static auto agentBehaviorName() noexcept -> const std::string &
  {
    static const std::string name = "agent";
    return name;
  }

  static auto modelBehaviorName() noexcept -> const std::string &
  {
    static const std::string name = "model";
    return name;
  }

  /// True for the controller names this entity type stands for.
  static auto drives(const std::string & behavior) noexcept -> bool
  {
    return behavior == behaviorName() or behavior == agentBehaviorName() or
           behavior == modelBehaviorName();
  }

  explicit SimulatorDrivenVehicleEntity(
    const std::string & name, const CanonicalizedEntityStatus &,
    const traffic_simulator_msgs::msg::VehicleParameters &,
    const std::string & behavior = behaviorName());

  ~SimulatorDrivenVehicleEntity() override = default;

  /// The updates requested since the last call, oldest first.
  auto takeGoalUpdates() -> std::vector<GoalUpdate>;

  void cancelRequest() override;

  /// An absolute, step SpeedAction before the start (status time <= 0) is the start speed; a
  /// model's vehicle takes it too (only then), though it takes no other speed.
  auto takeInitialSpeed() -> std::optional<double> override;

  auto getCurrentAction() const -> std::string override;

  auto onUpdate(const double current_time, const double step_time) -> void override;

  void requestAcquirePosition(const CanonicalizedLaneletPose &, const RouteOption &) override;

  void requestAcquirePosition(const geometry_msgs::msg::Pose &, const RouteOption &) override;

  void requestAssignRoute(
    const std::vector<geometry_msgs::msg::Pose> &, const RouteOption &) override;

  void requestAssignRoute(
    const std::vector<CanonicalizedLaneletPose> &, const RouteOption &) override;

  auto requestFollowTrajectory(
    const std::shared_ptr<traffic_simulator_msgs::msg::PolylineTrajectory> &) -> void override;

  auto requestLaneChange(const lanelet::Id) -> void override;

  auto requestLaneChange(const traffic_simulator::lane_change::Parameter &) -> void override;

  auto requestSpeedChange(
    const double target_speed, const speed_change::Transition,
    const speed_change::Constraint, const bool continuous) -> void override;

  void requestSpeedChange(
    const speed_change::RelativeTargetSpeed &, const speed_change::Transition,
    const speed_change::Constraint, const bool continuous) override;

  void requestSpeedChange(const double target_speed, const bool continuous) override;

  void requestSpeedChange(
    const speed_change::RelativeTargetSpeed &, const bool continuous) override;

private:
  /// A model's vehicle takes no goal, route or speed from the scenario.
  auto refuseForModel(const std::string & action) const -> void;

  const std::string behavior_;

  std::vector<GoalUpdate> goal_updates_;

  std::optional<double> initial_speed_;
};
}  // namespace entity
}  // namespace traffic_simulator

#endif  // TRAFFIC_SIMULATOR__ENTITY__SIMULATOR_DRIVEN_VEHICLE_ENTITY_HPP_
