// SPDX-License-Identifier: MIT
#include "ros_support.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <chrono>
#include <string>
#include <utility>

namespace mobile {
namespace {
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::TwistStamped;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::LaserScan;
using std_msgs::msg::String;
using diagnostic_msgs::msg::DiagnosticArray;
using visualization_msgs::msg::Marker;
using Clock = std::chrono::steady_clock;

class Navigator final : public rclcpp::Node {
public:
  Navigator() : Node("navigator"), grid_(make_grid()), tuning_(configure()), control_(tuning_) {
    const auto retained = rclcpp::QoS(1).transient_local();
    map_ = create_publisher<nav_msgs::msg::OccupancyGrid>("navigation/grid", retained);
    occupied_cells_ = create_publisher<Marker>("navigation/occupied_cells", retained);
    path_ = create_publisher<nav_msgs::msg::Path>("navigation/path", retained);
    status_ = create_publisher<String>("navigation/status", retained);
    candidate_ = create_publisher<TwistStamped>("navigation/cmd_candidate", 1);
    timing_ = create_publisher<DiagnosticArray>("navigation/control_timing", rclcpp::SensorDataQoS());
    const std::vector<double> goal = declare_parameter("goal", std::vector<double>{6.9, 4.9});
    if (goal.size() != 2 || !std::isfinite(goal[0]) || !std::isfinite(goal[1]))
      throw std::invalid_argument("invalid initial goal");
    if (declare_parameter("auto_goal", true)) goal_ = Point{goal[0], goal[1]};
    goal_sub_ = create_subscription<PoseStamped>("goal_pose", 10,
        [this](PoseStamped::ConstSharedPtr msg) {
          if (msg->header.frame_id != ros::frame || !std::isfinite(msg->pose.position.x) ||
              !std::isfinite(msg->pose.position.y)) {
            RCLCPP_WARN(get_logger(), "Rejected invalid goal or frame other than odom");
            return;
          }
          goal_ = Point{msg->pose.position.x, msg->pose.position.y};
          active_ = false;
          finished_ = false;
          control_.set_path({});
          publish_candidate({}, now());
        });
    odom_ = create_subscription<Odometry>("odometry/filtered", rclcpp::SensorDataQoS(),
        [this](Odometry::ConstSharedPtr msg) {
          const double stamp = ros::seconds(msg->header.stamp);
          if (stamp <= state_stamp_) return;
          state_ = ros::pose(msg->pose.pose);
          state_stamp_ = stamp;
        });
    scan_ = create_subscription<LaserScan>("sensors/scan", rclcpp::SensorDataQoS(),
        [this](LaserScan::ConstSharedPtr msg) { scan(*msg); });
    const auto period = declare_parameter("control_period_ms", 50);
    if (period < 10 || period > 100) throw std::invalid_argument("control period must be 10–100 ms");
    period_ms_ = period;
    timer_ = create_wall_timer(std::chrono::milliseconds(period),
        [this](const rclcpp::TimerInfo &info) { tick(info); });
  }

private:
  Grid make_grid() {
    const auto bounds = ros::rect(declare_parameter("bounds", std::vector<double>{0, 0, 8, 6}));
    const auto flat = declare_parameter("rectangles", std::vector<double>{});
    if (flat.size() % 4) throw std::invalid_argument("invalid obstacle rectangle count");
    std::vector<Rect> obstacles;
    for (std::size_t i = 0; i < flat.size(); i += 4)
      obstacles.push_back({flat[i], flat[i + 1], flat[i + 2], flat[i + 3]});
    const auto res = declare_parameter("resolution", .2);
    return {bounds, res, declare_parameter("footprint_radius", .32), obstacles};
  }
  Tuning configure() {
    Tuning t;
    t.max_v = declare_parameter("max_v", t.max_v);
    t.max_w = declare_parameter("max_w", t.max_w);
    t.distance_gain = declare_parameter("distance_gain", t.distance_gain);
    t.heading_gain = declare_parameter("heading_gain", t.heading_gain);
    t.tolerance = declare_parameter("tolerance", t.tolerance);
    t.linear_accel = declare_parameter("linear_accel", t.linear_accel);
    t.angular_accel = declare_parameter("angular_accel", t.angular_accel);
    t.state_timeout = declare_parameter("state_timeout", t.state_timeout);
    t.scan_timeout = declare_parameter("scan_timeout", t.scan_timeout);
    t.stop_distance = declare_parameter("stop_distance", t.stop_distance);
    return t;
  }
  void scan(const LaserScan &msg) {
    const double stamp = ros::seconds(msg.header.stamp);
    if (stamp <= scan_stamp_) return;
    scan_stamp_ = stamp;
    range_ = std::numeric_limits<double>::quiet_NaN();
    if (msg.header.frame_id != "laser_link" || !std::isfinite(msg.angle_min) ||
        !std::isfinite(msg.angle_increment) || msg.angle_increment <= 0 ||
        !std::isfinite(msg.range_min) || !std::isfinite(msg.range_max) ||
        msg.range_min < 0 || msg.range_max <= msg.range_min) return;
    bool seen = false;
    double nearest = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < msg.ranges.size(); ++i) {
      if (std::abs(msg.angle_min + i * msg.angle_increment) > .5) continue;
      const double reading = msg.ranges[i];
      if (reading == std::numeric_limits<double>::infinity()) {
        seen = true;
      } else if (reading == -std::numeric_limits<double>::infinity() ||
                 (std::isfinite(reading) && reading < msg.range_min)) {
        seen = true;
        nearest = 0.;
      } else if (std::isfinite(reading) && reading <= msg.range_max) {
        seen = true;
        nearest = std::min(nearest, reading);
      }
    }
    if (seen) range_ = nearest;
  }
  void publish_grid(const rclcpp::Time &time) {
    nav_msgs::msg::OccupancyGrid map;
    map.header.stamp = time;
    map.header.frame_id = ros::frame;
    map.info.map_load_time = time;
    map.info.resolution = grid_.resolution();
    map.info.width = grid_.width();
    map.info.height = grid_.height();
    const Rect b = grid_.bounds();
    map.info.origin = ros::to_ros({b.x0, b.y0, 0});
    Marker cells;
    cells.header = map.header;
    cells.ns = "inflated_grid";
    cells.type = Marker::CUBE_LIST;
    cells.action = Marker::ADD;
    cells.pose.orientation.w = 1.;
    cells.scale.x = cells.scale.y = grid_.resolution();
    cells.scale.z = .012;
    cells.color.r = .23;
    cells.color.g = .35;
    cells.color.b = .46;
    cells.color.a = .78;
    for (int y = 0; y < grid_.height(); ++y) {
      for (int x = 0; x < grid_.width(); ++x) {
        const bool occupied = !grid_.free({x, y});
        map.data.push_back(occupied ? 100 : 0);
        if (occupied) {
          const auto center = grid_.center({x, y});
          auto &point = cells.points.emplace_back();
          point.x = center.x;
          point.y = center.y;
          point.z = -.025;
        }
      }
    }
    map_->publish(map);
    occupied_cells_->publish(cells);
  }
  void plan(const rclcpp::Time &time) {
    const Cell invalid{-1, -1};
    const auto start_cell = grid_.cell({state_.x, state_.y});
    const auto goal_cell = grid_.cell(*goal_);
    const auto before = std::chrono::steady_clock::now();
    const auto result = search(grid_, start_cell.value_or(invalid), goal_cell.value_or(invalid));
    const auto elapsed = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - before).count();
    auto points = waypoints(grid_, result);
    if (!points.empty() && distance(points.back(), *goal_) > 1e-8) points.push_back(*goal_);
    nav_msgs::msg::Path path;
    path.header.frame_id = ros::frame;
    path.header.stamp = time;
    for (const auto point : points) {
      PoseStamped wp;
      wp.header = path.header;
      wp.pose = ros::to_ros({point.x, point.y, 0});
      path.poses.push_back(wp);
    }
    control_.set_path(std::move(points));
    path_->publish(path);
    active_ = true;
    RCLCPP_INFO(get_logger(), "A*: %zu cells, %zu expansions, %.3f m, %.1f us",
                result.cells.size(), result.expanded, result.length, elapsed);
  }
  void publish_candidate(Twist twist, const rclcpp::Time &time) {
    TwistStamped message;
    message.header.stamp = time;
    message.header.frame_id = ros::base;
    message.twist.linear.x = twist.v;
    message.twist.angular.z = twist.w;
    candidate_->publish(message);
  }
  void report_timing(const rclcpp::Time &time, const rclcpp::TimerInfo &info, Clock::time_point begin) {
    const double late_ms = (info.actual_call_time - info.expected_call_time).nanoseconds() / 1e6;
    const double work_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    const bool missed = late_ms + work_ms > period_ms_;
    DiagnosticArray report;
    report.header.stamp = time;
    report.status.emplace_back();
    auto &status = report.status.back();
    status.name = "navigation control timer";
    status.level = missed ? status.WARN : status.OK;
    status.message = missed ? "completed after next scheduled tick" : "within period";
    const auto value = [&](std::string name, double number) {
      auto &entry = status.values.emplace_back();
      entry.key = std::move(name);
      entry.value = std::to_string(number);
    };
    value("timer_lateness_ms", late_ms);
    value("control_work_ms", work_ms);
    value("deadline_missed", missed);
    if (state_stamp_ >= 0) value("state_age_sim_ms", 1000 * (time.seconds() - state_stamp_));
    if (scan_stamp_ >= 0) value("scan_age_sim_ms", 1000 * (time.seconds() - scan_stamp_));
    timing_->publish(report);
  }
  void tick(const rclcpp::TimerInfo &info) {
    const auto begin = Clock::now();
    const auto time = now();
    const double t = time.seconds();
    if (t <= 0 || t <= last_tick_) return;
    last_tick_ = t;
    if (!grid_sent_) {
      publish_grid(time);
      grid_sent_ = true;
    }
    Command command{{}, Status::idle};
    if (goal_ && !finished_) {
      if (!active_ && valid(state_) && state_stamp_ >= 0 && state_stamp_ <= t &&
          t - state_stamp_ <= tuning_.state_timeout) plan(time);
      command = active_ ? control_.step(state_, t, state_stamp_, scan_stamp_, range_) :
          Command{{}, Status::stale};
      if (command.status == Status::reached || command.status == Status::blocked) {
        finished_ = true;
        goal_.reset();
      }
    } else if (finished_) {
      command.status = last_status_;
    }
    publish_candidate(command.twist, time);
    if (command.status != last_status_ || !status_sent_) {
      String status;
      status.data = label(command.status);
      status_->publish(status);
      last_status_ = command.status;
      status_sent_ = true;
    }
    report_timing(time, info, begin);
  }

  Grid grid_;
  Tuning tuning_;
  Controller control_;
  Pose state_{};
  double state_stamp_{-1}, scan_stamp_{-1}, last_tick_{-1};
  double range_{std::numeric_limits<double>::quiet_NaN()};
  std::optional<Point> goal_;
  Status last_status_{Status::idle};
  bool active_{false}, grid_sent_{false}, status_sent_{false}, finished_{false};
  double period_ms_{};
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_;
  rclcpp::Publisher<Marker>::SharedPtr occupied_cells_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_;
  rclcpp::Publisher<String>::SharedPtr status_;
  rclcpp::Publisher<TwistStamped>::SharedPtr candidate_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr timing_;
  rclcpp::Subscription<PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
}
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mobile::Navigator>());
  rclcpp::shutdown();
}
