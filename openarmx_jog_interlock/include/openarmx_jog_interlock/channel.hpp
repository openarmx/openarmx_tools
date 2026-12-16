#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <memory>
#include <string>

namespace openarmx_jog_interlock {
enum class Source { Idle, Web, Rviz, Other, Local, Unavailable };

// Lifetime is one topic on one arm. No ownership is requested at construction.
// A lost session stays inhibited until end(), even if the other sender goes quiet.
class Channel {
 public:
  using Pose = geometry_msgs::msg::PoseStamped;
  using Grip = std_msgs::msg::Float64MultiArray;
  Channel(rclcpp::Node& node, const std::string& side, rclcpp::Publisher<Pose>::SharedPtr publisher);
  Channel(rclcpp::Node& node, const std::string& side, rclcpp::Publisher<Grip>::SharedPtr publisher);
  ~Channel();
  Source activity() const;
  Source begin();
  void end();
  bool publish(const Pose& msg);
  bool publish(const Grip& msg);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace openarmx_jog_interlock
