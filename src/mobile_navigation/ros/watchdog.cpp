// SPDX-License-Identifier: MIT
#include "ros_support.hpp"

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>

namespace mobile {
namespace {
using geometry_msgs::msg::Twist;
using geometry_msgs::msg::TwistStamped;

class Watchdog final : public rclcpp::Node {
public:
  Watchdog() : Node("watchdog"), guard_(declare_parameter("command_timeout", .28),
               declare_parameter("max_v", .45), declare_parameter("max_w", 1.4)) {
    output_ = create_publisher<Twist>("cmd_vel", 1);
    input_ = create_subscription<TwistStamped>("navigation/cmd_candidate", 1,
        [this](TwistStamped::ConstSharedPtr msg) {
          const double stamp = ros::seconds(msg->header.stamp);
          const auto &u = msg->twist;
          const bool planar = msg->header.frame_id == ros::base && u.linear.y == 0 &&
              u.linear.z == 0 && u.angular.x == 0 && u.angular.y == 0;
          guard_.accept({u.linear.x, u.angular.z}, stamp, now().seconds(), wall_seconds(), planar);
          tick();
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
  }

private:
  using Clock = std::chrono::steady_clock;
  double wall_seconds() const {
    return std::chrono::duration<double>(Clock::now() - origin_).count();
  }
  void tick() {
    const auto safe = guard_.output(now().seconds(), wall_seconds());
    Twist message;
    message.linear.x = safe.v;
    message.angular.z = safe.w;
    output_->publish(message);
  }

  const Clock::time_point origin_{Clock::now()};
  CommandGuard guard_;
  rclcpp::Publisher<Twist>::SharedPtr output_;
  rclcpp::Subscription<TwistStamped>::SharedPtr input_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
}
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mobile::Watchdog>());
  rclcpp::shutdown();
}
