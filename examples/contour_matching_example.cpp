// Copyright (c) 2026 Neobotix GmbH
// SPDX-License-Identifier: MIT

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "neo_perception2/contour_matching.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("contour_matching_example");

  try {
    // These offsets position the template embedded in neo_perception2.
    // They must be calibrated for the contour/scanner used by your application.
    auto scan_topic = node->declare_parameter<std::string>("scan_topic", "/scan");
    const auto offset_x = node->declare_parameter<double>("offset_x", 0.58);
    const auto offset_y = node->declare_parameter<double>("offset_y", -0.29);
    const auto offset_yaw = node->declare_parameter<double>("offset_yaw", -0.56);
    const auto lookup_frame = node->declare_parameter<std::string>("lookup_frame", "base_link");

    if (scan_topic.empty() || lookup_frame.empty() ||
      !std::isfinite(offset_x) || !std::isfinite(offset_y) || !std::isfinite(offset_yaw))
    {
      throw std::invalid_argument("Topic/frame names must be nonempty and offsets must be finite");
    }

    // This creates the matcher and its start_matching, stop_matching and
    // init_contour_pose services on this node. No docking controller is created.
    const auto matcher = std::make_shared<ContourMatching>(
      node, scan_topic, offset_x, offset_y, offset_yaw);

    // frame_id is the parent frame used by the matcher (default: map).
    // lookup_frame is independent: TF can express that detection in any
    // connected frame, including base_link, odom or the scanner frame.
    const auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    const tf2_ros::TransformListener listener(
      *buffer,
      tf2_ros::TransformListener::RequiredInterfaces(
        node->get_node_base_interface(), node->get_node_logging_interface(),
        node->get_node_parameters_interface(), node->get_node_topics_interface()),
      false);
    const auto publisher = node->create_publisher<geometry_msgs::msg::TransformStamped>(
      "contour_transform", 10);

    const auto timer = node->create_wall_timer(
      500ms, [&]()
      {
        // A buffered TF can outlive a stopped/reset matching session. Only
        // report a pose after this matcher has accepted a contour in this session.
        if (!matcher->isMatchingEnabled() || !matcher->has_valid_match_) {
          return;
        }

        try {
          // lookupTransform(target, source, time) returns the pose of source
          // expressed in target. The matcher currently names its child docking_link.
          const auto transform = buffer->lookupTransform(
            lookup_frame, "docking_link", tf2::TimePointZero);
          publisher->publish(transform);
          const auto & position = transform.transform.translation;
          RCLCPP_INFO_THROTTLE(
            node->get_logger(), *node->get_clock(), 2000,
            "Accepted contour in %s: x=%.3f y=%.3f z=%.3f yaw=%.3f rad",
            transform.header.frame_id.c_str(), position.x, position.y, position.z,
            tf2::getYaw(transform.transform.rotation));
        } catch (const tf2::TransformException & exception) {
          RCLCPP_WARN_THROTTLE(
            node->get_logger(), *node->get_clock(), 2000,
            "Waiting for TF %s <- docking_link: %s", lookup_frame.c_str(), exception.what());
        }
      });

    RCLCPP_INFO(
      node->get_logger(),
      "Ready. Call start_matching to begin. Accepted contours are reported in '%s' "
      "on contour_transform; stop_matching stops and resets matching.", lookup_frame.c_str());
    // One executor serializes the matcher services, scan callback and timer.
    rclcpp::spin(node);
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(node->get_logger(), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
