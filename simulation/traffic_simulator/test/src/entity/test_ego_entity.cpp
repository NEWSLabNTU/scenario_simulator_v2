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

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <traffic_simulator/api/configuration.hpp>
#include <traffic_simulator/entity/ego_entity.hpp>

#include "../catalogs.hpp"
#include "../helper_functions.hpp"

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

using traffic_simulator::entity::EgoEntity;

/*
   scensim #323: the ego's velocity limit is its controller's maxSpeed bounded by its own
   Performance.maxSpeed. The interpreter passes DBL_MAX when the controller has no maxSpeed;
   T9's scenario set 7.0 only as Performance.maxSpeed, the vehicle side was told DBL_MAX, and
   the ego drove through 7 m/s, which the simulator then refused as out of range.

   The ego is unmanaged (managed_ego:=false), as under scensim: no Autoware is launched and
   setVelocityLimit only records the limit, which getBehaviorParameter returns. The forward
   to the velocity-limit API carries the same value.
*/
class EgoVelocityLimitTest : public testing::Test
{
protected:
  EgoVelocityLimitTest()
  : node(std::make_shared<rclcpp::Node>(
      "test_ego_entity", rclcpp::NodeOptions().parameter_overrides(
                           {{"managed_ego", false}, {"initialize_duration", 30}}))),
    configuration(mapDirectory(), "."),
    pose(makeCanonicalizedLaneletPose(120659)),
    bbox(makeBoundingBox()),
    status(makeCanonicalizedEntityStatus(
      pose, bbox, 0.0, "ego", traffic_simulator_msgs::msg::EntityType::EGO)),
    parameters([] {
      auto p = getVehicleParameters();
      p.performance.max_speed = 7.0;
      return p;
    }()),
    ego("ego", status, parameters, configuration, node->get_node_parameters_interface())
  {
  }

  // Configuration wants a map directory with a point cloud too; the test map has none
  ~EgoVelocityLimitTest() override { std::filesystem::remove_all(mapPath()); }

  static auto mapPath() -> std::filesystem::path
  {
    return std::filesystem::temp_directory_path() /
           ("test_ego_entity_map_" + std::to_string(getpid()));
  }

  static auto mapDirectory() -> std::filesystem::path
  {
    const auto directory = mapPath();
    std::filesystem::create_directories(directory);
    std::filesystem::copy_file(
      ament_index_cpp::get_package_share_directory("traffic_simulator") +
        "/map/standard_map/lanelet2_map.osm",
      directory / "lanelet2_map.osm", std::filesystem::copy_options::overwrite_existing);
    std::ofstream(directory / "pointcloud_map.pcd");
    return directory;
  }

  auto limit() const { return ego.getBehaviorParameter().dynamic_constraints.max_speed; }

  rclcpp::Node::SharedPtr node;
  traffic_simulator::Configuration configuration;
  traffic_simulator::lanelet_pose::CanonicalizedLaneletPose pose;
  traffic_simulator_msgs::msg::BoundingBox bbox;
  traffic_simulator::entity_status::CanonicalizedEntityStatus status;
  traffic_simulator_msgs::msg::VehicleParameters parameters;
  EgoEntity ego;
};

TEST_F(EgoVelocityLimitTest, aControllerWithoutMaxSpeedLeavesThePerformanceMaxSpeed)
{
  ego.setVelocityLimit(std::numeric_limits<double>::max());  // what T9's controller sent
  EXPECT_DOUBLE_EQ(limit(), 7.0);
}

TEST_F(EgoVelocityLimitTest, theLowerOfControllerAndPerformanceMaxSpeedWins)
{
  ego.setVelocityLimit(5.0);
  EXPECT_DOUBLE_EQ(limit(), 5.0);
  ego.setVelocityLimit(9.0);
  EXPECT_DOUBLE_EQ(limit(), 7.0);
}

TEST_F(EgoVelocityLimitTest, aNonFiniteControllerMaxSpeedLeavesThePerformanceMaxSpeed)
{
  ego.setVelocityLimit(std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(limit(), 7.0);
  ego.setVelocityLimit(std::numeric_limits<double>::quiet_NaN());
  EXPECT_DOUBLE_EQ(limit(), 7.0);
}
