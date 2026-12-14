// SPDX-License-Identifier: MIT
#pragma once
#include "navigation.hpp"
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace mobile::ros {
inline constexpr char frame[] = "odom";
inline constexpr char base[] = "base_link";
inline double seconds(const builtin_interfaces::msg::Time &stamp) {
  return stamp.sec + stamp.nanosec * 1e-9;
}
inline double yaw(const geometry_msgs::msg::Quaternion &q) {
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(norm) || norm < .5 || norm > 1.5)
    return std::numeric_limits<double>::quiet_NaN();
  return std::atan2(2 * (q.w * q.z + q.x * q.y), norm - 2 * (q.y * q.y + q.z * q.z));
}
inline geometry_msgs::msg::Quaternion quaternion(double heading) {
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(heading / 2);
  q.w = std::cos(heading / 2);
  return q;
}
inline Pose pose(const geometry_msgs::msg::Pose &p) {
  return {p.position.x, p.position.y, yaw(p.orientation)};
}
inline geometry_msgs::msg::Pose to_ros(Pose p) {
  geometry_msgs::msg::Pose result;
  result.position.x = p.x;
  result.position.y = p.y;
  result.orientation = quaternion(p.yaw);
  return result;
}
inline Rect rect(const std::vector<double> &values) {
  if (values.size() != 4) throw std::invalid_argument("bounds must contain four coordinates");
  return {values[0], values[1], values[2], values[3]};
}
}
