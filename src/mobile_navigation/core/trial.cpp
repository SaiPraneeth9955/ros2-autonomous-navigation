// SPDX-License-Identifier: MIT
#include "navigation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace mobile;
namespace {
constexpr double dt = .05, body_radius = .25;
struct Scenario {
  std::string mode;
  unsigned seed{};
  Pose start;
  Point goal;
  Rect bounds{};
  double resolution{}, deadline{}, noise_v{}, noise_w{}, noise_yaw{};
  double drop_from{}, drop_until{}, slip_from{}, slip_until{}, slip_scale{}, hazard_at{};
  Rect hazard{};
  std::vector<Rect> obstacles;
};
Scenario input() {
  Scenario s;
  std::size_t count;
  if (!(std::cin >> s.mode >> s.seed >> s.start.x >> s.start.y >> s.start.yaw >> s.goal.x >>
        s.goal.y >> s.bounds.x0 >> s.bounds.y0 >> s.bounds.x1 >> s.bounds.y1 >> s.resolution >>
        s.deadline >> s.noise_v >> s.noise_w >> s.noise_yaw >> s.drop_from >> s.drop_until >>
        s.slip_from >> s.slip_until >> s.slip_scale >> s.hazard_at >> s.hazard.x0 >> s.hazard.y0 >>
        s.hazard.x1 >> s.hazard.y1 >> count) || s.deadline <= 0 || s.deadline > 600 || count > 256)
    throw std::invalid_argument("invalid trial input");
  if (s.mode != "estimation" && s.mode != "planning" && s.mode != "navigation")
    throw std::invalid_argument("invalid trial mode");
  for (std::size_t i = 0; i < count; ++i) {
    Rect r;
    if (!(std::cin >> r.x0 >> r.y0 >> r.x1 >> r.y1)) throw std::invalid_argument("missing obstacle");
    s.obstacles.push_back(r);
  }
  return s;
}
bool between(double t, double a, double b) { return a <= t && t < b; }
double ray(Point o, Point d, Rect r) {
  double begin = 0, end = 6;
  for (int axis = 0; axis < 2; ++axis) {
    const double origin = axis ? o.y : o.x, delta = axis ? d.y : d.x;
    const double low = axis ? r.y0 : r.x0, high = axis ? r.y1 : r.x1;
    if (std::abs(delta) < 1e-12) {
      if (origin < low || origin > high) return 6;
      continue;
    }
    const double a = (low - origin) / delta, b = (high - origin) / delta;
    begin = std::max(begin, std::min(a, b));
    end = std::min(end, std::max(a, b));
  }
  return begin <= end ? begin : 6.;
}
double scan(Pose p, const std::vector<Rect> &walls) {
  double nearest = 6;
  const Point origin{p.x + .10 * std::cos(p.yaw), p.y + .10 * std::sin(p.yaw)};
  // Sample the same forward sector that the ROS controller monitors.
  for (int i = -8; i <= 8; ++i) {
    const double a = p.yaw + i * .06;
    for (Rect wall : walls)
      nearest = std::min(nearest, ray(origin, {std::cos(a), std::sin(a)}, wall));
  }
  return nearest;
}
double tracking_error(Pose p, const std::vector<Point> &path) {
  if (path.empty()) return -1;
  double error = distance({p.x, p.y}, path.front());
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Point a = path[i - 1], b = path[i];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double fraction = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) /
                                          (dx * dx + dy * dy), 0., 1.);
    error = std::min(error, distance({p.x, p.y}, {a.x + fraction * dx, a.y + fraction * dy}));
  }
  return error;
}
using Clock = std::chrono::steady_clock;
double micros(Clock::time_point start) {
  return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
}
void run(const Scenario &s) {
  const Grid grid(s.bounds, s.resolution, .32, s.obstacles);
  const auto start = grid.cell({s.start.x, s.start.y}), goal = grid.cell(s.goal);
  const Cell invalid{-1, -1};
  Plan a;
  if (s.mode == "planning") {
    for (int i = -3; i < 30; ++i) {
      for (bool astar : {i % 2 == 0, i % 2 != 0}) {
        const auto before = Clock::now();
        const auto p = search(grid, start.value_or(invalid), goal.value_or(invalid), astar);
        const double latency = micros(before);
        if (i >= 0)
          std::cout << "plan," << i << ',' << (astar ? "astar" : "dijkstra") << ','
                    << !p.cells.empty() << ',' << p.length << ',' << p.expanded << ',' << latency << '\n';
      }
    }
    return;
  }
  if (s.mode == "navigation")
    a = search(grid, start.value_or(invalid), goal.value_or(invalid));
  auto path = waypoints(grid, a);
  if (!path.empty() && distance(path.back(), s.goal) > 1e-8) path.push_back(s.goal);
  if (s.mode == "navigation") {
    double processed_length = 0;
    for (std::size_t i = 1; i < path.size(); ++i) processed_length += distance(path[i - 1], path[i]);
    std::cout << "route," << a.cells.size() << ',' << a.length << ',' << path.size()
              << ',' << processed_length << '\n';
  }
  for (const Point p : path) std::cout << "path," << p.x << ',' << p.y << '\n';
  Controller controller;
  controller.set_path(path);
  Ekf ekf(s.start);
  Pose truth = s.start, wheel = s.start;
  std::mt19937 wheel_random(s.seed), imu_random(s.seed ^ 0xB46Du);
  std::normal_distribution<double> wheel_normal, imu_normal;
  std::vector<Rect> walls = s.obstacles;
  const auto [x0, y0, x1, y1] = s.bounds;
  walls.insert(walls.end(), {{x0 - .1, y0 - .1, x0, y1 + .1}, {x1, y0 - .1, x1 + .1, y1 + .1},
                             {x0, y0 - .1, x1, y0}, {x0, y1, x1, y1 + .1}});
  Twist applied{};
  bool hazard_added = false, prior_collision = false;
  int collisions = 0;
  const char *outcome = "timeout";
  for (int k = 0; k <= std::lround(s.deadline / dt); ++k) {
    const double t = dt * k;
    if (!hazard_added && s.hazard_at >= 0 && t >= s.hazard_at) {
      walls.push_back(s.hazard);
      hazard_added = true;
    }
    if (s.mode == "estimation") applied = {.32 + .09 * std::sin(t * .9), .34 * std::cos(t * .48)};
    if (k) truth = advance(truth, applied, dt);
    const auto wheels = wheel_motion(applied, .08, .34);
    Twist measured = body_motion(wheels, .08, .34);
    if (between(t, s.slip_from, s.slip_until)) {
      measured.v *= s.slip_scale;
      measured.w += .18;
    }
    measured.v += s.noise_v * wheel_normal(wheel_random);
    measured.w += s.noise_w * wheel_normal(wheel_random);
    if (k) wheel = advance(wheel, measured, dt);
    const auto predict_start = Clock::now();
    if (!ekf.predict(measured, t)) throw std::runtime_error("prediction rejected generated data");
    const bool imu = !between(t, s.drop_from, s.drop_until);
    const double imu_yaw = truth.yaw + s.noise_yaw * imu_normal(imu_random);
    if (imu) ekf.correct_yaw(imu_yaw,
                              std::max(1e-5, s.noise_yaw * s.noise_yaw), t);
    const double estimator_us = micros(predict_start);
    const Pose estimate = ekf.pose();
    const double range = s.mode == "navigation" ? scan(truth, walls) : 6;
    const bool collision = s.mode == "navigation" &&
        std::any_of(walls.begin(), walls.end(), [&](Rect r) {
          return clearance({truth.x, truth.y}, r) <= body_radius;
        });
    collisions += collision && !prior_collision;
    prior_collision = collision;
    const auto control_start = Clock::now();
    const Command command = s.mode == "navigation" ? controller.step(estimate, t, t, t, range) :
        Command{applied, Status::idle};
    const double controller_us = micros(control_start);
    applied = command.twist;
    std::cout << "sample," << t << ',' << truth.x << ',' << truth.y << ',' << truth.yaw << ','
              << wheel.x << ',' << wheel.y << ',' << wheel.yaw << ',' << estimate.x << ','
              << estimate.y << ',' << estimate.yaw << ',' << imu << ',' << range << ','
              << applied.v << ',' << applied.w << ',' << label(command.status) << ',' << collision
              << ',' << tracking_error(truth, path) << ',' << estimator_us << ',' << controller_us << '\n';
    if (collision) { outcome = "collision"; break; }
    if (command.status == Status::reached || command.status == Status::blocked ||
        command.status == Status::proximity) { outcome = label(command.status); break; }
  }
  if (s.mode == "estimation") outcome = "measured";
  std::cout << "outcome," << outcome << ',' << collisions << '\n';
}
}  // namespace

int main() {
  try {
    std::cout << std::setprecision(12);
    run(input());
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
