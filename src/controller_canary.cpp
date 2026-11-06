// Engineering-only wiring canary for the SocialMPC controller.
//
// This harness instantiates the real plugin with a real Nav2 Costmap2DROS,
// publishes a real people_msgs/People stream and a real
// obstacle_distance_msgs/ObstacleDistance transform, then calls
// computeVelocityCommands() once so the controller publishes its own
// people-consumption diagnostics.  It is not a scientific run and never
// produces a scored episode.

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_social_mpc_controller/social_mpc_controller.hpp"
#include "nav_msgs/msg/path.hpp"
#include "obstacle_distance_msgs/msg/obstacle_distance.hpp"
#include "people_msgs/msg/people.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "social_mpc_canary", "/task_generator_node/Ai2_Bot2");
  node->set_parameter(rclcpp::Parameter("use_sim_time", false));

  // Static map->base_link so Costmap2DROS can resolve the robot pose.
  auto static_tf = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = node->now();
  transform.header.frame_id = "map";
  transform.child_frame_id = "base_link";
  transform.transform.translation.x = 0.0;
  transform.transform.translation.y = 0.0;
  transform.transform.translation.z = 0.0;
  transform.transform.rotation.w = 1.0;
  static_tf->sendTransform(transform);

  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("costmap", false);
  costmap->configure();
  costmap->activate();

  nav2_social_mpc_controller::SocialMPCController controller;
  controller.configure(node, "FollowPath", tf_buffer, costmap);
  controller.activate();

  auto people_pub = node->create_publisher<people_msgs::msg::People>(
    "/people", rclcpp::SensorDataQoS());
  auto obstacle_pub = node->create_publisher<obstacle_distance_msgs::msg::ObstacleDistance>(
    "obstacle_distance", rclcpp::SystemDefaultsQoS());
  // LifecycleNode::create_publisher returns a LifecyclePublisher; activate the
  // canary's own publishers explicitly.
  people_pub->on_activate();
  obstacle_pub->on_activate();

  people_msgs::msg::People people;
  people.header.frame_id = "map";
  people.header.stamp = node->now();
  people_msgs::msg::Person person;
  person.name = "canary_person";
  person.position.x = 2.0;
  person.position.y = 0.0;
  person.position.z = 0.0;
  person.velocity.x = 0.0;
  person.velocity.y = 0.0;
  person.velocity.z = 0.0;
  person.reliability = 1.0;
  people.people.push_back(person);

  obstacle_distance_msgs::msg::ObstacleDistance od;
  od.header.frame_id = "map";
  od.header.stamp = people.header.stamp;
  od.info.width = 20;
  od.info.height = 20;
  od.info.resolution = 0.5;
  od.info.origin.position.x = -5.0;
  od.info.origin.position.y = -5.0;
  od.distances.assign(400, 5.0);
  od.indexes.assign(400, 0);

  nav_msgs::msg::Path plan;
  plan.header.frame_id = "map";
  plan.header.stamp = people.header.stamp;
  for (double x = 0.0; x <= 5.0; x += 0.5) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = plan.header;
    pose.pose.position.x = x;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.w = 1.0;
    plan.poses.push_back(pose);
  }
  controller.setPlan(plan);

  geometry_msgs::msg::PoseStamped robot_pose;
  robot_pose.header.frame_id = "map";
  robot_pose.header.stamp = people.header.stamp;
  robot_pose.pose.position.x = 0.0;
  robot_pose.pose.position.y = 0.0;
  robot_pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist speed;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(costmap->get_node_base_interface());

  // Publish a few times so the controller's subscriptions receive both
  // messages, then drive exactly one control cycle.
  for (int i = 0; i < 20; ++i) {
    people.header.stamp = node->now();
    od.header.stamp = people.header.stamp;
    people_pub->publish(people);
    obstacle_pub->publish(od);
    executor.spin_some();
    std::this_thread::sleep_for(50ms);
  }
  auto cmd = controller.computeVelocityCommands(robot_pose, speed, nullptr);
  RCLCPP_INFO(node->get_logger(), "[CANARY] cmd_vx=%.3f", cmd.twist.linear.x);
  for (int i = 0; i < 10; ++i) {
    executor.spin_some();
    std::this_thread::sleep_for(50ms);
  }

  controller.deactivate();
  costmap->deactivate();
  rclcpp::shutdown();
  return 0;
}
