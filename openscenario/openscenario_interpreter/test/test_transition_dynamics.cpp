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

#include <openscenario_interpreter/scope.hpp>
#include <openscenario_interpreter/syntax/transition_dynamics.hpp>
#include <pugixml.hpp>
#include <scenario_simulator_exception/exception.hpp>
#include <string>

using openscenario_interpreter::Scope;
using openscenario_interpreter::TransitionDynamics;
using Constraint = traffic_simulator::speed_change::Constraint;

/// The speed change a SpeedAction's SpeedActionDynamics hands to traffic_simulator.
static auto speedChange(const std::string & shape, const std::string & dimension, double value)
  -> Constraint
{
  pugi::xml_document document;
  auto node = document.append_child("SpeedActionDynamics");
  node.append_attribute("dynamicsShape") = shape.c_str();
  node.append_attribute("dynamicsDimension") = dimension.c_str();
  node.append_attribute("value") = value;
  Scope scope(nullptr);
  return static_cast<Constraint>(TransitionDynamics(node, scope));
}

/// A rate is a constant acceleration of that value, as before.
TEST(TransitionDynamics, aRateIsAnAcceleration)
{
  const auto constraint = speedChange("linear", "rate", 2.0);
  EXPECT_EQ(constraint.type, Constraint::Type::LONGITUDINAL_ACCELERATION);
  EXPECT_DOUBLE_EQ(constraint.value, 2.0);
}

/// A time is the change's duration, not an acceleration of that value.
TEST(TransitionDynamics, aTimeIsADuration)
{
  for (const auto shape : {"linear", "cubic", "step"}) {
    const auto constraint = speedChange(shape, "time", 4.0);
    EXPECT_EQ(constraint.type, Constraint::Type::TIME) << shape;
    EXPECT_DOUBLE_EQ(constraint.value, 4.0) << shape;
  }
}

/// traffic_simulator has no speed change over a distance: a transition over one is refused,
/// not taken as an acceleration of that value.
TEST(TransitionDynamics, aChangeOverADistanceIsRefused)
{
  for (const auto shape : {"linear", "cubic"}) {
    EXPECT_THROW(speedChange(shape, "distance", 20.0), common::SyntaxError) << shape;
  }
}

/// A step reaches its target at once, whatever its dimension, so a step over a distance is
/// still a step.
TEST(TransitionDynamics, aStepOverADistanceIsAStep)
{
  EXPECT_NO_THROW(speedChange("step", "distance", 20.0));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
