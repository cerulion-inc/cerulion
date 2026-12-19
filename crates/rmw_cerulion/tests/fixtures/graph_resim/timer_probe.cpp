// SPDX-License-Identifier: AGPL-3.0-only
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>

#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

using namespace std::chrono_literals;

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false)
    .start_parameter_event_publisher(false).use_clock_thread(true)
    .parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  auto node = std::make_shared<rclcpp::Node>("timer_probe", options);
  tf2_ros::Buffer buffer(node->get_clock());
  tf2_ros::TransformListener listener(buffer, node, true);
  int observed = 0;
  auto timer = rclcpp::create_timer(node, node->get_clock(), rclcpp::Duration(1s), [&] {
    int transform = -1;
    try {
      transform = buffer.lookupTransform("map", "base", tf2::TimePointZero).header.stamp.sec;
    } catch (const tf2::TransformException&) {}
    ++observed;
    std::cout << "timer-effect " << node->now().nanoseconds() << " " << transform << " " << observed
              << std::endl;
  });
  auto data = node->create_subscription<std_msgs::msg::Int32>(
    "/stage", 8, [&](std_msgs::msg::Int32::ConstSharedPtr value) {
      std::cout << "timer-subscription " << node->now().nanoseconds() << " " << observed
                << " " << value->data << std::endl;
    });
  if (const auto* dir = std::getenv("GRAPH_FIXTURE_SYNC")) {
    std::ofstream(std::filesystem::path(dir) / "timer-ready") << "ready";
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
}
