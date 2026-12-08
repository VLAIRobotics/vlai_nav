#include <thread>
#include <utility>
#include <vector>
#include <gtest/gtest.h>
#include <nav2_util/lifecycle_node.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <tf2_ros/buffer.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include "bringup/temporal_obstacle_layer.hpp"

TEST(TemporalObstacleLayer, TransformsObstaclesPreservesPriorAndExpiresMarks)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<nav2_util::LifecycleNode>("temporal_layer_regression");
  node->declare_parameter("obstacles.point_retention", 0.2);
  node->declare_parameter("obstacles.subcell_geometry", true);
  node->declare_parameter("obstacles.observation_topic", "/test_temporal_points");
  tf2_ros::Buffer tf(node->get_clock());
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "odom";
  transform.transform.translation.x = 1.0;
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf.setTransform(transform, "regression", true));
  nav2_costmap_2d::LayeredCostmap parent("map", false, true);
  parent.resizeMap(10, 10, 1.0, 0.0, 0.0);
  auto layer = std::make_shared<bringup::TemporalObstacleLayer>();
  layer->initialize(&parent, "obstacles", &tf, node, nullptr);
  auto publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/test_temporal_points", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  const auto discovery_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (publisher->get_subscription_count() == 0 &&
    std::chrono::steady_clock::now() < discovery_deadline)
  {
    executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(publisher->get_subscription_count(), 0U);
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "odom";
  cloud.header.stamp = node->now();
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz"); modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> x(cloud,"x"), y(cloud,"y"), z(cloud,"z");
  *x = 2.5; *y = 3.5; *z = 0.3;
  publisher->on_activate();
  publisher->publish(cloud);
  for (int i = 0; i < 5; ++i) {
    executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  nav2_costmap_2d::Costmap2D master(10, 10, 1.0, 0.0, 0.0, 0);
  const auto reset_prior = [&]() {
    master.resetMap(0, 0, 10, 10);
    master.setCost(1, 1, nav2_costmap_2d::LETHAL_OBSTACLE);
    master.setCost(8, 8, nav2_costmap_2d::NO_INFORMATION);
  };
  const auto update = [&]() {
    double minx=0, miny=0, maxx=0, maxy=0;
    layer->updateBounds(0, 0, 0, &minx, &miny, &maxx, &maxy);
    layer->updateCosts(master, 0, 0, 10, 10);
  };
  reset_prior(); update();
  EXPECT_EQ(master.getCost(3,3), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(master.getCost(2,3), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(master.getCost(1,1), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(master.getCost(8,8), nav2_costmap_2d::NO_INFORMATION);
  EXPECT_TRUE(layer->isCurrent());
  std::vector<nav2_obstacle_geometry::Bounds> support;
  EXPECT_TRUE(layer->obstacleGeometry(3.5, 3.5, support));
  std::this_thread::sleep_for(std::chrono::milliseconds(210));
  EXPECT_FALSE(layer->obstacleGeometry(3.5, 3.5, support));
  reset_prior(); update();
  EXPECT_EQ(master.getCost(3,3), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(master.getCost(1,1), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(master.getCost(8,8), nav2_costmap_2d::NO_INFORMATION);
  EXPECT_FALSE(layer->isCurrent());
  executor.remove_node(node->get_node_base_interface());
  layer.reset(); node.reset(); rclcpp::shutdown();
}

void checkMeasuredPositionsAndCoarseClears(bool subcell)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<nav2_util::LifecycleNode>("temporal_fine_cells");
  node->declare_parameter("obstacles.observation_topic", "/test_fine_points");
  node->declare_parameter("obstacles.point_retention", 5.0);
  node->declare_parameter("obstacles.clearing_resolution", 0.10);
  node->declare_parameter("obstacles.subcell_geometry", subcell);
  node->declare_parameter("obstacles.geometry_margin", 0.0);
  node->declare_parameter("obstacles.footprint_clearing_enabled", false);
  tf2_ros::Buffer tf(node->get_clock());
  nav2_costmap_2d::LayeredCostmap parent("odom", false, true);
  parent.resizeMap(40, 40, 0.05, -1.0, -1.0);
  auto layer = std::make_shared<bringup::TemporalObstacleLayer>();
  layer->initialize(&parent, "obstacles", &tf, node, nullptr);
  auto publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/test_fine_points", rclcpp::SensorDataQoS());
  publisher->on_activate();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!publisher->get_subscription_count() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(publisher->get_subscription_count(), 0U);
  nav2_costmap_2d::Costmap2D master(40, 40, 0.05, -1.0, -1.0, 0);
  const auto update = [&]() {
      master.resetMap(0, 0, 40, 40);
      double min_x = -1, min_y = -1, max_x = 1, max_y = 1;
      layer->updateBounds(0, 0, 0, &min_x, &min_y, &max_x, &max_y);
      layer->updateCosts(master, 0, 0, 40, 40);
    };
  const auto send = [&](const std::vector<std::pair<float, float>> & points, bool clear,
    bool integrate = true) {
      sensor_msgs::msg::PointCloud2 cloud;
      cloud.header.frame_id = "odom";
      cloud.header.stamp = node->now();
      sensor_msgs::PointCloud2Modifier modifier(cloud);
      modifier.setPointCloud2Fields(4,
        "x", 1, sensor_msgs::msg::PointField::FLOAT32,
        "y", 1, sensor_msgs::msg::PointField::FLOAT32,
        "z", 1, sensor_msgs::msg::PointField::FLOAT32,
        "operation", 1, sensor_msgs::msg::PointField::UINT8);
      modifier.resize(points.size());
      sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
      sensor_msgs::PointCloud2Iterator<std::uint8_t> op(cloud, "operation");
      for (const auto & point : points) {
        *x = point.first; *y = point.second; *z = 0.3F; *op = clear ? 1U : 0U;
        ++x; ++y; ++z; ++op;
      }
      publisher->publish(cloud);
      for (int i = 0; i < 5; ++i) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (integrate) update();
    };
  const auto cost = [&](double x, double y) {
      unsigned int mx = 0, my = 0;
      EXPECT_TRUE(master.worldToMap(x, y, mx, my));
      return master.getCost(mx, my);
    };
  // A snapped 10cm center can paint a 5cm cell almost 10cm nearer than the hit.
  send({{0.35F, 0.011F}}, false);
  EXPECT_EQ(cost(0.31, 0.01), 254);
  send({{0.35F, 0.05F}}, true);
  send({{0.399F, 0.011F}}, false);
  EXPECT_EQ(cost(0.31, 0.01), 0);
  EXPECT_EQ(cost(0.375, 0.01), 254);
  if (subcell) {
    std::vector<nav2_obstacle_geometry::Bounds> geometry;
    ASSERT_TRUE(layer->obstacleGeometry(.375, .01, geometry));
    ASSERT_FALSE(geometry.empty());
    EXPECT_NEAR(geometry.front().min_x, .399, 1e-6);
    send({}, false, false);
    double min_x = -1., min_y = -1., max_x = 1., max_y = 1.;
    layer->updateBounds(0., 0., 0., &min_x, &min_y, &max_x, &max_y);
    EXPECT_FALSE(layer->isCurrent());
    EXPECT_TRUE(layer->obstacleGeometry(.375, .01, geometry));
    EXPECT_NEAR(geometry.front().min_x, .399, 1e-6);
    update();
  }


  const std::vector<std::pair<float, float>> cells{
    {0.121F, 0.121F}, {0.181F, 0.121F}, {0.121F, 0.181F}, {0.181F, 0.181F},
    {-0.121F, -0.121F}, {-0.181F, -0.121F}, {-0.121F, -0.181F}, {-0.181F, -0.181F}};
  send(cells, false);
  send({{0.201F, 0.181F}}, false);
  for (const auto & point : cells) EXPECT_EQ(cost(point.first, point.second), 254);
  send({{0.15F, 0.15F}, {-0.15F, -0.15F}}, true);
  for (const auto & point : cells) EXPECT_EQ(cost(point.first, point.second), 0);
  EXPECT_EQ(cost(0.201, 0.181), 254);
  executor.remove_node(node->get_node_base_interface());
  layer.reset(); node.reset(); rclcpp::shutdown();
}

TEST(TemporalObstacleLayer, MeasuredPositionsAndCoarseClearsRespectFineCells)
{
  checkMeasuredPositionsAndCoarseClears(false);
}

TEST(TemporalObstacleLayer, SubcellSupportAndCoarseClearsRemainConsistent)
{
  checkMeasuredPositionsAndCoarseClears(true);
}
