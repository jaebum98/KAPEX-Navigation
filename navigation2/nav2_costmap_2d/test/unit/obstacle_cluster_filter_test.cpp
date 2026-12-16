// Copyright (c) 2026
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

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace nav2_costmap_2d
{

class ObstacleClusterFilterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void configure(const std::vector<rclcpp::Parameter> & overrides = {}, double resolution = 0.02)
  {
    layer_.reset();
    layers_.reset();
    tf_.reset();
    node_.reset();
    node_ = std::make_shared<nav2_util::LifecycleNode>(
      "obstacle_cluster_test", "", rclcpp::NodeOptions().parameter_overrides(overrides));
    node_->declare_parameter("track_unknown_space", false);
    node_->declare_parameter("transform_tolerance", 0.3);
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    layers_ = std::make_unique<LayeredCostmap>("map", false, false);
    const auto cells = static_cast<unsigned int>(std::ceil(10.0 / resolution));
    layers_->resizeMap(cells, cells, resolution, -5.0, -5.0);
    layer_ = std::make_shared<ObstacleLayer>();
    layer_->initialize(layers_.get(), "obstacles", tf_.get(), node_, nullptr);
    layers_->addPlugin(layer_);
    ASSERT_TRUE(
      node_->set_parameter(
        rclcpp::Parameter("obstacles.footprint_clearing_enabled", false)).successful);
  }

  void enableFilter(double resolution = 0.02)
  {
    configure(
      {rclcpp::Parameter("obstacles.min_obstacle_points", 3),
        rclcpp::Parameter("obstacles.obstacle_cluster_distance", 0.1)}, resolution);
  }

  void observe(
    const std::vector<std::array<float, 3>> & points, bool marking = true,
    bool clearing = false, double max_range = 100.0, double min_range = 0.0)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (const auto & point : points) {
      *x = point[0];
      *y = point[1];
      *z = point[2];
      ++x;
      ++y;
      ++z;
    }
    geometry_msgs::msg::Point origin;
    origin.z = 0.5;
    Observation observation(origin, cloud, max_range, min_range, 100.0, 0.0);
    layer_->addStaticObservation(observation, marking, clearing);
  }

  unsigned char cost(double x, double y)
  {
    unsigned int mx = 0, my = 0;
    EXPECT_TRUE(layer_->worldToMap(x, y, mx, my));
    return layer_->getCost(mx, my);
  }

  void update()
  {
    layers_->updateMap(0.0, 0.0, 0.0);
  }

  nav2_util::LifecycleNode::SharedPtr node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<LayeredCostmap> layers_;
  std::shared_ptr<ObstacleLayer> layer_;
};

TEST_F(ObstacleClusterFilterTest, DefaultPreservesSinglePoints)
{
  configure();
  observe({{1.01F, 0.01F, 0.5F}});
  update();
  EXPECT_EQ(cost(1.01, 0.01), LETHAL_OBSTACLE);
}

TEST_F(ObstacleClusterFilterTest, RejectsSmallClustersAndKeepsConnectedChains)
{
  // The endpoints are farther apart than the tolerance; intermediate links connect them.
  for (const auto resolution : {0.02, 0.06}) {
    enableFilter(resolution);
    observe(
      {
        {-1.16F, -1.01F, 0.5F}, {1.01F, 1.01F, 0.5F},
        {-1.01F, -1.01F, 0.5F}, {2.01F, 2.01F, 0.5F},
        {-1.09F, -1.01F, 0.5F}, {2.08F, 2.01F, 0.5F}});
    update();
    EXPECT_EQ(cost(-1.16, -1.01), LETHAL_OBSTACLE);
    EXPECT_EQ(cost(-1.01, -1.01), LETHAL_OBSTACLE);
    EXPECT_EQ(cost(-1.09, -1.01), LETHAL_OBSTACLE);
    EXPECT_EQ(cost(1.01, 1.01), FREE_SPACE);
    EXPECT_EQ(cost(2.01, 2.01), FREE_SPACE);
    EXPECT_EQ(cost(2.08, 2.01), FREE_SPACE);
  }
}

TEST_F(ObstacleClusterFilterTest, CountsPointsRatherThanCellsAndUsesXYDistance)
{
  enableFilter();
  observe({{1.001F, 1.001F, 0.1F}, {1.002F, 1.002F, 0.9F}, {1.003F, 1.003F, 1.5F}});
  update();
  EXPECT_EQ(cost(1.001, 1.001), LETHAL_OBSTACLE);
}

TEST_F(ObstacleClusterFilterTest, UsesEuclideanDistanceRatherThanBucketMembership)
{
  enableFilter();
  observe({{1.001F, 1.001F, 0.5F}, {1.099F, 1.099F, 0.5F}, {1.098F, 1.098F, 0.5F}});
  update();
  EXPECT_EQ(cost(1.001, 1.001), FREE_SPACE);
  EXPECT_EQ(cost(1.099, 1.099), FREE_SPACE);
}

TEST_F(ObstacleClusterFilterTest, DoesNotCombineSeparateObservations)
{
  enableFilter();
  observe({{1.01F, 1.01F, 0.5F}});
  observe({{1.02F, 1.01F, 0.5F}});
  observe({{1.03F, 1.01F, 0.5F}});
  update();
  EXPECT_EQ(cost(1.01, 1.01), FREE_SPACE);
  EXPECT_EQ(cost(1.03, 1.01), FREE_SPACE);
}

TEST_F(ObstacleClusterFilterTest, InvalidAndOutOfHeightPointsDoNotSupportClusters)
{
  enableFilter();
  const auto nan = std::numeric_limits<float>::quiet_NaN();
  const auto inf = std::numeric_limits<float>::infinity();
  observe(
    {
      {1.01F, 1.01F, 0.5F}, {1.02F, 1.01F, 3.0F}, {1.03F, 1.01F, -0.1F},
      {1.04F, 1.01F, nan}, {1.05F, 1.01F, inf}, {nan, 1.01F, 0.5F},
      {1.01F, inf, 0.5F}});
  update();
  EXPECT_EQ(cost(1.01, 1.01), FREE_SPACE);
}

TEST_F(ObstacleClusterFilterTest, OutOfMapAndOutOfRangePointsDoNotSupportClusters)
{
  enableFilter();
  observe({{4.99F, 0.01F, 0.5F}, {5.01F, 0.01F, 0.5F}, {5.02F, 0.01F, 0.5F}});
  observe(
    {{1.98F, 0.0F, 0.5F}, {2.01F, 0.0F, 0.5F}, {2.03F, 0.0F, 0.5F}},
    true, false, 10.0, 2.0);
  observe(
    {{-1.98F, 0.0F, 0.5F}, {-2.01F, 0.0F, 0.5F}, {-2.03F, 0.0F, 0.5F}},
    true, false, 2.0);
  update();
  EXPECT_EQ(cost(4.99, 0.01), FREE_SPACE);
  EXPECT_EQ(cost(2.01, 0.0), FREE_SPACE);
  EXPECT_EQ(cost(-1.98, 0.0), FREE_SPACE);
}

TEST_F(ObstacleClusterFilterTest, RejectedSinglePointStillClearsExistingObstacle)
{
  enableFilter();
  unsigned int mx, my;
  ASSERT_TRUE(layer_->worldToMap(1.01, 0.0, mx, my));
  layer_->setCost(mx, my, LETHAL_OBSTACLE);
  // The lone return is rejected for marking, but its ray must still clear the old cell.
  observe({{2.01F, 0.0F, 0.5F}}, true, true);
  update();
  EXPECT_EQ(cost(1.01, 0.0), FREE_SPACE);
  EXPECT_EQ(cost(2.01, 0.0), FREE_SPACE);
}

TEST_F(ObstacleClusterFilterTest, RuntimeParametersChangeMarking)
{
  enableFilter();
  observe({{1.01F, 1.01F, 0.5F}, {1.21F, 1.01F, 0.5F}, {1.41F, 1.01F, 0.5F}});
  update();
  EXPECT_EQ(cost(1.01, 1.01), FREE_SPACE);
  ASSERT_TRUE(
    node_->set_parameter(
      rclcpp::Parameter("obstacles.obstacle_cluster_distance", 0.25)).successful);
  update();
  EXPECT_EQ(cost(1.01, 1.01), LETHAL_OBSTACLE);

  layer_->clearStaticObservations(true, true);
  observe({{-1.01F, -1.01F, 0.5F}});
  ASSERT_TRUE(
    node_->set_parameter(
      rclcpp::Parameter(
        "obstacles.min_obstacle_points",
        1)).successful);
  update();
  EXPECT_EQ(cost(-1.01, -1.01), LETHAL_OBSTACLE);
}

TEST_F(ObstacleClusterFilterTest, RejectsInvalidRuntimeParametersWithoutApplyingBatch)
{
  enableFilter();
  for (const auto minimum : {0, -1}) {
    EXPECT_FALSE(
      node_->set_parameter(
        rclcpp::Parameter("obstacles.min_obstacle_points", minimum)).successful);
  }
  for (const auto distance : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    EXPECT_FALSE(
      node_->set_parameter(
        rclcpp::Parameter("obstacles.obstacle_cluster_distance", distance)).successful);
  }
  EXPECT_FALSE(
    node_->set_parameters_atomically(
      {rclcpp::Parameter("obstacles.min_obstacle_points", 1),
        rclcpp::Parameter("obstacles.obstacle_cluster_distance", -1.0)}).successful);
  observe({{1.01F, 1.01F, 0.5F}});
  update();
  EXPECT_EQ(cost(1.01, 1.01), FREE_SPACE);
  EXPECT_EQ(node_->get_parameter("obstacles.min_obstacle_points").as_int(), 3);
}

TEST_F(ObstacleClusterFilterTest, RejectsInvalidStartupParameters)
{
  EXPECT_THROW(
    configure({rclcpp::Parameter("obstacles.min_obstacle_points", 0)}),
    std::invalid_argument);
  EXPECT_THROW(
    configure({rclcpp::Parameter("obstacles.obstacle_cluster_distance", 0.0)}),
    std::invalid_argument);
  EXPECT_THROW(
    configure(
      {rclcpp::Parameter(
          "obstacles.obstacle_cluster_distance",
          std::numeric_limits<double>::quiet_NaN())}), std::invalid_argument);
}

TEST_F(ObstacleClusterFilterTest, EmptyObservationDoesNotMark)
{
  enableFilter();
  observe({});
  EXPECT_NO_THROW(update());
  EXPECT_EQ(cost(1.01, 1.01), FREE_SPACE);
}

}  // namespace nav2_costmap_2d
