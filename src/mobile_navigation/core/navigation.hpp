// SPDX-License-Identifier: MIT
#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

namespace mobile {
constexpr double pi = 3.14159265358979323846;
struct Point { double x{}, y{}; };
struct Pose { double x{}, y{}, yaw{}; };
struct Twist { double v{}, w{}; };
struct Wheels { double left{}, right{}; };
struct Rect { double x0, y0, x1, y1; };
struct Cell {
  int x, y;
  bool operator==(Cell other) const { return x == other.x && y == other.y; }
};
using Covariance = std::array<std::array<double, 3>, 3>;

bool valid(Pose p);
bool valid(Twist u);
double angle(double radians);
double distance(Point a, Point b);
double clearance(Point p, Rect r);
Point local(Point p, Pose frame);
Pose advance(Pose p, Twist u, double dt);
Twist body_motion(Wheels wheels, double radius, double track);
Wheels wheel_motion(Twist u, double radius, double track);

class Ekf {
public:
  explicit Ekf(Pose initial = {}, double wheel_linear_sigma = .04,
               double wheel_angular_sigma = .12);
  bool predict(Twist u, double stamp);
  bool correct_yaw(double yaw, double variance, double stamp);
  Pose pose() const { return pose_; }
  const Covariance &covariance() const { return covariance_; }
  std::optional<double> stamp() const { return stamp_; }

private:
  Pose pose_;
  Covariance covariance_{{{.0025, 0, 0}, {0, .0025, 0}, {0, 0, .01}}};
  double linear_sigma_, angular_sigma_;
  std::optional<double> stamp_, corrected_;
};

class Grid {
public:
  Grid(Rect bounds, double resolution, double footprint, const std::vector<Rect> &obstacles);
  std::optional<Cell> cell(Point p) const;
  Point center(Cell c) const;
  bool free(Cell c) const;
  int width() const { return width_; }
  int height() const { return height_; }
  Rect bounds() const { return bounds_; }
  double resolution() const { return resolution_; }

private:
  Rect bounds_;
  double resolution_;
  int width_, height_;
  std::vector<bool> free_;
};

struct Plan { std::vector<Cell> cells; std::size_t expanded{}; double length{}; };
Plan search(const Grid &grid, Cell start, Cell goal, bool astar = true);
std::vector<Point> waypoints(const Grid &grid, const Plan &plan);

struct Tuning {
  double max_v{.45}, max_w{1.4}, distance_gain{1.2}, heading_gain{2.4};
  double tolerance{.09}, linear_accel{.65}, angular_accel{3.0};
  double state_timeout{.25}, scan_timeout{.35}, stop_distance{.48};
};
enum class Status { idle, tracking, reached, blocked, stale, proximity };
const char *label(Status status);
struct Command { Twist twist; Status status; };
class CommandGuard {
public:
  CommandGuard(double timeout, double max_v, double max_w);
  bool accept(Twist command, double stamp, double now, double received, bool planar);
  Twist output(double now, double wall_now) const;

private:
  double timeout_, max_v_, max_w_, stamp_{-1}, received_{-1};
  Twist command_{};
  bool armed_{false};
};
class Controller {
public:
  explicit Controller(Tuning tuning = {});
  void set_path(std::vector<Point> path);
  Command step(Pose p, double now, double state_stamp, double scan_stamp, double range);
  Command stop(Status reason);

private:
  Tuning tuning_;
  std::vector<Point> path_;
  std::size_t target_{};
  Twist previous_{};
  std::optional<double> last_;
};
}  // namespace mobile
