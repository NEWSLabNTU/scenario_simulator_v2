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

#include <scenario_simulator_exception/exception.hpp>
#include <traffic_simulator/entity/misc_object_entity.hpp>

#include "../catalogs.hpp"
#include "../helper_functions.hpp"

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

namespace speed_change = traffic_simulator::speed_change;
using Constraint = speed_change::Constraint;
using Transition = speed_change::Transition;

/// An entity that takes EntityBase's speed changes as they are (a misc object refuses them) and
/// keeps its speed between updates, so that a test sees what a speed change requests.
class SpeedEntity : public traffic_simulator::entity::MiscObjectEntity
{
public:
  using MiscObjectEntity::MiscObjectEntity;

  void onUpdate(const double current_time, const double step_time) override
  {
    EntityBase::onUpdate(current_time, step_time);
  }

  void requestSpeedChange(const double target_speed, const bool continuous) override
  {
    EntityBase::requestSpeedChange(target_speed, continuous);
  }

  void requestSpeedChange(
    const speed_change::RelativeTargetSpeed & target_speed, const bool continuous) override
  {
    EntityBase::requestSpeedChange(target_speed, continuous);
  }

  void requestSpeedChange(
    const double target_speed, const Transition transition, const Constraint constraint,
    const bool continuous) override
  {
    EntityBase::requestSpeedChange(target_speed, transition, constraint, continuous);
  }

  using EntityBase::requestSpeedChange;

  auto getBehaviorParameter() const -> traffic_simulator_msgs::msg::BehaviorParameter override
  {
    return behavior_parameter_;
  }

  void setBehaviorParameter(
    const traffic_simulator_msgs::msg::BehaviorParameter & parameter) override
  {
    behavior_parameter_ = parameter;
  }

  auto targetSpeed() const { return target_speed_; }

private:
  traffic_simulator_msgs::msg::BehaviorParameter behavior_parameter_;
};

class SpeedChangeConstraintTest : public testing::Test
{
protected:
  SpeedChangeConstraintTest()
  : name((activateLaneletWrapper("standard_map"), "npc")),
    pose(makeCanonicalizedLaneletPose(120659)),
    bbox(makeBoundingBox())
  {
  }

  auto entity(const double speed = 0.0) -> std::unique_ptr<SpeedEntity>
  {
    auto e = std::make_unique<SpeedEntity>(
      name,
      makeCanonicalizedEntityStatus(
        pose, bbox, speed, name, traffic_simulator_msgs::msg::EntityType::VEHICLE),
      traffic_simulator_msgs::msg::MiscObjectParameters{});
    e->onUpdate(0.0, step_time);
    return e;
  }

  /// `frames` updates after a request, the entity's speed unchanged by them.
  static auto run(SpeedEntity & e, const int frames) -> void
  {
    for (int frame = 1; frame <= frames; ++frame) {
      e.onPostUpdate(frame * step_time, step_time);
      e.onUpdate(frame * step_time, step_time);
    }
  }

  static constexpr double step_time = 0.05;
  const std::string name;
  traffic_simulator::lanelet_pose::CanonicalizedLaneletPose pose;
  traffic_simulator_msgs::msg::BoundingBox bbox;
};

/// A step to an absolute speed over a time (OpenSCENARIO's step SpeedAction with
/// dynamicsDimension time) holds a continuous target, as the same step at a rate does.
TEST_F(SpeedChangeConstraintTest, aStepOverATimeHoldsAContinuousTarget)
{
  for (const auto type : {Constraint::Type::LONGITUDINAL_ACCELERATION, Constraint::Type::TIME}) {
    auto e = entity();
    e->requestSpeedChange(4.0, Transition::STEP, Constraint(type, 0.0), true);
    EXPECT_DOUBLE_EQ(e->getCurrentTwist().linear.x, 4.0);
    run(*e, 10);
    EXPECT_EQ(e->targetSpeed(), std::optional<double>(4.0)) << static_cast<int>(type);
  }
}

/// Without continuous, a step over a time releases its target once reached, as before.
TEST_F(SpeedChangeConstraintTest, aStepOverATimeReleasesAnOrdinaryTarget)
{
  for (const auto type : {Constraint::Type::LONGITUDINAL_ACCELERATION, Constraint::Type::TIME}) {
    auto e = entity();
    e->requestSpeedChange(4.0, Transition::STEP, Constraint(type, 0.0), false);
    run(*e, 10);
    EXPECT_EQ(e->targetSpeed(), std::nullopt) << static_cast<int>(type);
  }
}

/// A linear change over a time accelerates at (target - speed) / time and, continuous, holds
/// its target once reached.
TEST_F(SpeedChangeConstraintTest, aLinearChangeOverATimeHoldsAContinuousTarget)
{
  auto e = entity();
  e->requestSpeedChange(5.0, Transition::LINEAR, Constraint(Constraint::Type::TIME, 4.0), true);
  EXPECT_DOUBLE_EQ(e->getCurrentAccel().linear.x, 1.25);
  e->setLinearVelocity(5.0);
  run(*e, 10);
  EXPECT_EQ(e->targetSpeed(), std::optional<double>(5.0));
}

/// A continuous step to a speed relative to another entity, over a time, follows that entity
/// as the same step at a rate does; it used to be refused.
TEST_F(SpeedChangeConstraintTest, aContinuousRelativeStepOverATimeIsTaken)
{
  for (const auto type : {Constraint::Type::LONGITUDINAL_ACCELERATION, Constraint::Type::TIME}) {
    auto e = entity();
    std::unordered_map<std::string, traffic_simulator::entity_status::CanonicalizedEntityStatus>
      others;
    others.emplace(
      "lead", makeCanonicalizedEntityStatus(
                pose, bbox, 3.0, "lead", traffic_simulator_msgs::msg::EntityType::VEHICLE));
    e->setOtherStatus(others);
    const speed_change::RelativeTargetSpeed target(
      "lead", speed_change::RelativeTargetSpeed::Type::DELTA, 1.0);
    EXPECT_NO_THROW(e->requestSpeedChange(target, Transition::STEP, Constraint(type, 0.0), true))
      << static_cast<int>(type);
    EXPECT_DOUBLE_EQ(e->getCurrentTwist().linear.x, 4.0);
    run(*e, 10);
    EXPECT_EQ(e->targetSpeed(), std::optional<double>(4.0)) << static_cast<int>(type);
  }
}

/// A continuous relative target cannot be planned over a time by jerk (AUTO): still refused.
TEST_F(SpeedChangeConstraintTest, aContinuousRelativeAutoChangeOverATimeIsRefused)
{
  auto e = entity();
  std::unordered_map<std::string, traffic_simulator::entity_status::CanonicalizedEntityStatus>
    others;
  others.emplace(
    "lead", makeCanonicalizedEntityStatus(
              pose, bbox, 3.0, "lead", traffic_simulator_msgs::msg::EntityType::VEHICLE));
  e->setOtherStatus(others);
  const speed_change::RelativeTargetSpeed target(
    "lead", speed_change::RelativeTargetSpeed::Type::DELTA, 1.0);
  EXPECT_THROW(
    e->requestSpeedChange(target, Transition::AUTO, Constraint(Constraint::Type::TIME, 4.0), true),
    common::SemanticError);
}
