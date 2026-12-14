// SPDX-License-Identifier: MIT
#include "ros_support.hpp"

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <deque>
#include <mutex>
#include <random>

namespace mobile {
namespace {
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::Imu;
struct Heading { double stamp, yaw, variance; };

class Estimator final : public rclcpp::Node {
public:
  Estimator()
      : Node("estimator"), origin_{declare_parameter("start_x", .9),
          declare_parameter("start_y", .9), declare_parameter("start_yaw", 0.)},
        filter_(origin_, declare_parameter("wheel_linear_sigma", .04),
                 declare_parameter("wheel_angular_sigma", .12)), wheel_pose_(origin_),
        wheel_random_(declare_parameter("seed", 11)),
        imu_random_(static_cast<unsigned>(get_parameter("seed").as_int()) ^ 0xB46Du),
        noise_(declare_parameter("noise", std::vector<double>{0, 0, 0})),
        drop_(declare_parameter("drop", std::vector<double>{-1, -1})),
        slip_(declare_parameter("slip", std::vector<double>{-1, -1, 1})),
        tf_(*this) {
    if (noise_.size() != 3 || drop_.size() != 2 || slip_.size() != 3 ||
        std::any_of(noise_.begin(), noise_.end(), [](double n) { return !std::isfinite(n) || n < 0; }))
      throw std::invalid_argument("invalid disturbance configuration");
    fused_ = create_publisher<Odometry>("odometry/filtered", 10);
    wheel_ = create_publisher<Odometry>("odometry/wheel", 10);
    imu_out_ = create_publisher<Imu>("sensors/imu", rclcpp::SensorDataQoS());
    imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    wheel_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions imu_options, wheel_options;
    imu_options.callback_group = imu_group_;
    wheel_options.callback_group = wheel_group_;
    imu_ = create_subscription<Imu>("sim/imu", rclcpp::SensorDataQoS(),
        [this](Imu::ConstSharedPtr message) { imu_sample(*message); }, imu_options);
    encoders_ = create_subscription<Odometry>("sim/wheel", rclcpp::SensorDataQoS(),
        [this](Odometry::ConstSharedPtr message) { wheel_sample(*message); }, wheel_options);
  }

private:
  void imu_sample(Imu sample) {
    const double stamp = ros::seconds(sample.header.stamp);
    if (!first_imu_) first_imu_ = stamp;
    const double elapsed = stamp - *first_imu_;
    if ((last_imu_ && stamp <= *last_imu_) || sample.orientation_covariance[0] < 0) return;
    last_imu_ = stamp;
    if (drop_[0] <= elapsed && elapsed < drop_[1]) return;
    const double offset = noise_[2] * imu_normal_(imu_random_);
    const double yaw = angle(ros::yaw(sample.orientation) + origin_.yaw + offset);
    if (!std::isfinite(yaw)) return;
    const double base_variance = sample.orientation_covariance[8];
    const double variance = (std::isfinite(base_variance) && base_variance > 0 ?
                             base_variance : .0001) + noise_[2] * noise_[2];
    {
      const std::lock_guard<std::mutex> lock(headings_mutex_);
      headings_.push_back({stamp, yaw, variance});
      if (headings_.size() > 200) headings_.pop_front();
    }
    sample.header.frame_id = "imu_link";
    // Preserve the simulator's reference frame and roll/pitch in the telemetry stream.
    const auto q = sample.orientation;
    const Eigen::Quaterniond perturbed = Eigen::AngleAxisd(offset, Eigen::Vector3d::UnitZ()) *
        Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized();
    sample.orientation.x = perturbed.x();
    sample.orientation.y = perturbed.y();
    sample.orientation.z = perturbed.z();
    sample.orientation.w = perturbed.w();
    sample.orientation_covariance[8] = variance;
    imu_out_->publish(sample);
  }

  void wheel_sample(const Odometry &sample) {
    const double stamp = ros::seconds(sample.header.stamp);
    if (!first_wheel_) first_wheel_ = stamp;
    const double elapsed = stamp - *first_wheel_;
    Twist motion{sample.twist.twist.linear.x, sample.twist.twist.angular.z};
    if (slip_[0] <= elapsed && elapsed < slip_[1]) {
      motion.v *= slip_[2];
      motion.w += .18;
    }
    motion.v += noise_[0] * wheel_normal_(wheel_random_);
    motion.w += noise_[1] * wheel_normal_(wheel_random_);
    const auto previous = filter_.stamp();
    if (!filter_.predict(motion, stamp)) return;
    if (previous && stamp - *previous <= .5)
      wheel_pose_ = advance(wheel_pose_, motion, stamp - *previous);
    std::optional<Heading> measurement;
    {
      const std::lock_guard<std::mutex> lock(headings_mutex_);
      while (!headings_.empty() && headings_.front().stamp <= stamp) {
        measurement = headings_.front();
        headings_.pop_front();
      }
    }
    if (measurement) filter_.correct_yaw(measurement->yaw, measurement->variance, measurement->stamp);

    Odometry output;
    output.header = sample.header;
    output.header.frame_id = ros::frame;
    output.child_frame_id = ros::base;
    output.twist.twist.linear.x = motion.v;
    output.twist.twist.angular.z = motion.w;
    output.pose.pose = ros::to_ros(wheel_pose_);
    wheel_->publish(output);

    output.pose.pose = ros::to_ros(filter_.pose());
    const auto &p = filter_.covariance();
    const std::array<int, 3> axes{0, 1, 5};
    for (int i = 0; i < 3; ++i) {
      output.pose.covariance[6 * (i + 2) + (i + 2)] = 1e6;
      for (int j = 0; j < 3; ++j) output.pose.covariance[6 * axes[i] + axes[j]] = p[i][j];
    }
    fused_->publish(output);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = output.header;
    tf.child_frame_id = output.child_frame_id;
    tf.transform.translation.x = output.pose.pose.position.x;
    tf.transform.translation.y = output.pose.pose.position.y;
    tf.transform.rotation = output.pose.pose.orientation;
    tf_.sendTransform(tf);
  }

  Pose origin_;
  Ekf filter_;
  Pose wheel_pose_;
  std::mt19937 wheel_random_, imu_random_;
  std::normal_distribution<double> wheel_normal_, imu_normal_;
  std::vector<double> noise_, drop_, slip_;
  std::optional<double> first_imu_, first_wheel_, last_imu_;
  std::mutex headings_mutex_;
  std::deque<Heading> headings_;
  rclcpp::CallbackGroup::SharedPtr imu_group_, wheel_group_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Publisher<Odometry>::SharedPtr fused_, wheel_;
  rclcpp::Publisher<Imu>::SharedPtr imu_out_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Odometry>::SharedPtr encoders_;
};
}
}
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  const auto estimator = std::make_shared<mobile::Estimator>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
  executor.add_node(estimator);
  executor.spin();
  rclcpp::shutdown();
}
