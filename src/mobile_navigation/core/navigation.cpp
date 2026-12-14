// SPDX-License-Identifier: MIT
#include "navigation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace mobile {
namespace {
bool positive(double x) { return std::isfinite(x) && x > 0; }
bool valid(Point p) { return std::isfinite(p.x) && std::isfinite(p.y); }
bool valid(Rect r) { return valid(Point{r.x0, r.y0}) && valid(Point{r.x1, r.y1}) &&
                            r.x0 < r.x1 && r.y0 < r.y1; }
double sinc(double x) {
  if (std::abs(x) < 1e-4) return 1 - x * x / 6;
  return std::sin(x) / x;
}
double sinc_derivative(double x) {
  if (std::abs(x) < 1e-4) return -x / 3 + x * x * x / 30;
  return (x * std::cos(x) - std::sin(x)) / (x * x);
}
Covariance sandwich(const Covariance &a, const Covariance &p) {
  Covariance ap{}, result{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) ap[i][j] += a[i][k] * p[k][j];
  for (int i = 0; i < 3; ++i)
    for (int j = i; j < 3; ++j) {
      for (int k = 0; k < 3; ++k) result[i][j] += ap[i][k] * a[j][k];
      result[j][i] = result[i][j];
    }
  return result;
}
bool finite_covariance(const Covariance &p) {
  for (int i = 0; i < 3; ++i) {
    if (p[i][i] < 0) return false;
    for (double value : p[i]) if (!std::isfinite(value)) return false;
  }
  return true;
}
bool fresh(double now, double stamp, double timeout) {
  return std::isfinite(stamp) && stamp >= 0 && stamp <= now && now - stamp <= timeout;
}
}  // namespace

bool valid(Pose p) { return valid(Point{p.x, p.y}) && std::isfinite(p.yaw); }
bool valid(Twist u) { return std::isfinite(u.v) && std::isfinite(u.w); }
double angle(double radians) {
  double wrapped = std::remainder(radians, 2 * pi);
  return wrapped == pi ? -pi : wrapped;
}
double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }
double clearance(Point p, Rect r) {
  return std::hypot(std::max({r.x0 - p.x, 0.0, p.x - r.x1}),
                    std::max({r.y0 - p.y, 0.0, p.y - r.y1}));
}
Point local(Point p, Pose frame) {
  const double x = p.x - frame.x, y = p.y - frame.y;
  return {std::cos(frame.yaw) * x + std::sin(frame.yaw) * y,
          -std::sin(frame.yaw) * x + std::cos(frame.yaw) * y};
}
Pose advance(Pose p, Twist u, double dt) {
  if (!valid(p) || !valid(u) || !std::isfinite(dt) || dt < 0)
    throw std::invalid_argument("invalid pose, twist or integration interval");
  const double half = .5 * u.w * dt;
  const double length = u.v * dt * sinc(half);
  const Pose next{p.x + length * std::cos(p.yaw + half),
                  p.y + length * std::sin(p.yaw + half), angle(p.yaw + 2 * half)};
  if (!valid(next)) throw std::invalid_argument("non-finite integrated pose");
  return next;
}
Twist body_motion(Wheels w, double radius, double track) {
  if (!positive(radius) || !positive(track) || !std::isfinite(w.left) ||
      !std::isfinite(w.right)) throw std::invalid_argument("invalid wheel input or geometry");
  Twist result{radius * (.5 * w.left + .5 * w.right), radius / track * (w.right - w.left)};
  if (!valid(result)) throw std::invalid_argument("non-finite body motion");
  return result;
}
Wheels wheel_motion(Twist u, double radius, double track) {
  if (!positive(radius) || !positive(track) || !valid(u))
    throw std::invalid_argument("invalid body twist or wheel geometry");
  Wheels result{(u.v - .5 * track * u.w) / radius, (u.v + .5 * track * u.w) / radius};
  if (!std::isfinite(result.left) || !std::isfinite(result.right))
    throw std::invalid_argument("non-finite wheel motion");
  return result;
}

Ekf::Ekf(Pose initial, double linear, double angular)
    : pose_(initial), linear_sigma_(linear), angular_sigma_(angular) {
  if (!valid(initial) || !positive(linear) || !positive(angular))
    throw std::invalid_argument("invalid EKF configuration");
  pose_.yaw = angle(pose_.yaw);
}
bool Ekf::predict(Twist u, double stamp) {
  if (!valid(u) || std::abs(u.v) > 5 || std::abs(u.w) > 15 ||
      !std::isfinite(stamp) || stamp < 0 || (stamp_ && stamp <= *stamp_)) return false;
  // Re-anchor the clock across a data gap. Never integrate a sample over the missing interval.
  if (!stamp_ || stamp - *stamp_ > .5) {
    if (stamp_) for (int i = 0; i < 3; ++i) covariance_[i][i] += .04;
    stamp_ = stamp;
    return true;
  }
  const double dt = stamp - *stamp_;
  const double half = u.w * dt / 2;
  const double length = u.v * dt * sinc(half);
  const double c = std::cos(pose_.yaw + half), s = std::sin(pose_.yaw + half);
  const double dw = u.v * dt * dt / 2 * sinc_derivative(half);
  const std::array<double, 3> gv{dt * sinc(half) * c, dt * sinc(half) * s, 0};
  const std::array<double, 3> gw{dw * c - .5 * dt * length * s,
                                 dw * s + .5 * dt * length * c, dt};
  const Covariance f{{{1, 0, -length * s}, {0, 1, length * c}, {0, 0, 1}}};
  Covariance p = sandwich(f, covariance_);
  for (int i = 0; i < 3; ++i)
    for (int j = i; j < 3; ++j) {
      p[i][j] += gv[i] * gv[j] * linear_sigma_ * linear_sigma_ +
                 gw[i] * gw[j] * angular_sigma_ * angular_sigma_;
      if (i == j) p[i][i] += dt * (i == 2 ? .0016 : .0001);
      p[j][i] = p[i][j];
    }
  if (!finite_covariance(p)) return false;
  pose_ = advance(pose_, u, dt);
  covariance_ = p;
  stamp_ = stamp;
  return true;
}
bool Ekf::correct_yaw(double yaw, double variance, double stamp) {
  if (!std::isfinite(yaw) || !positive(variance) || !stamp_ ||
      !fresh(*stamp_, stamp, .075) || (corrected_ && stamp <= *corrected_)) return false;
  corrected_ = stamp;
  const double residual = angle(angle(yaw) - pose_.yaw);
  const double innovation = covariance_[2][2] + variance;
  if (std::abs(residual) > std::max(.35, 5 * std::sqrt(innovation))) return false;
  std::array<double, 3> gain{};
  Covariance a{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  for (int i = 0; i < 3; ++i) {
    gain[i] = covariance_[i][2] / innovation;
    a[i][2] -= gain[i];
  }
  Covariance p = sandwich(a, covariance_);
  for (int i = 0; i < 3; ++i)
    for (int j = i; j < 3; ++j) {
      p[i][j] += gain[i] * gain[j] * variance;
      p[j][i] = p[i][j];
    }
  const Pose corrected{pose_.x + gain[0] * residual, pose_.y + gain[1] * residual,
                       angle(pose_.yaw + gain[2] * residual)};
  if (!finite_covariance(p) || !valid(corrected)) return false;
  pose_ = corrected;
  covariance_ = p;
  return true;
}

Grid::Grid(Rect bounds, double resolution, double footprint, const std::vector<Rect> &obstacles)
    : bounds_(bounds), resolution_(resolution) {
  if (!valid(bounds) || !positive(resolution) || !std::isfinite(footprint) || footprint < 0 ||
      std::any_of(obstacles.begin(), obstacles.end(), [](Rect r) { return !valid(r); }))
    throw std::invalid_argument("invalid grid geometry");
  const double columns = std::floor((bounds.x1 - bounds.x0) / resolution + 1e-9);
  const double rows = std::floor((bounds.y1 - bounds.y0) / resolution + 1e-9);
  if (columns < 1 || rows < 1 || columns * rows > 2000000)
    throw std::invalid_argument("grid dimensions outside supported range");
  width_ = static_cast<int>(columns);
  height_ = static_cast<int>(rows);
  free_.resize(static_cast<std::size_t>(width_) * height_);
  const double buffer = footprint + std::sqrt(.5) * resolution;
  for (int y = 0; y < height_; ++y)
    for (int x = 0; x < width_; ++x) {
      const Point p = center({x, y});
      free_[y * width_ + x] = p.x - bounds.x0 > buffer && p.y - bounds.y0 > buffer &&
          bounds.x1 - p.x > buffer && bounds.y1 - p.y > buffer &&
          std::none_of(obstacles.begin(), obstacles.end(),
                       [&](Rect r) { return clearance(p, r) <= buffer; });
    }
}
std::optional<Cell> Grid::cell(Point p) const {
  if (!valid(p) || p.x < bounds_.x0 || p.y < bounds_.y0 ||
      p.x >= bounds_.x0 + width_ * resolution_ || p.y >= bounds_.y0 + height_ * resolution_)
    return std::nullopt;
  return Cell{static_cast<int>((p.x - bounds_.x0) / resolution_),
              static_cast<int>((p.y - bounds_.y0) / resolution_)};
}
Point Grid::center(Cell c) const {
  return {bounds_.x0 + (c.x + .5) * resolution_, bounds_.y0 + (c.y + .5) * resolution_};
}
bool Grid::free(Cell c) const {
  return c.x >= 0 && c.y >= 0 && c.x < width_ && c.y < height_ &&
      free_[c.y * width_ + c.x];
}
Plan search(const Grid &grid, Cell start, Cell goal, bool astar) {
  Plan result;
  if (!grid.free(start) || !grid.free(goal)) return result;
  constexpr double diagonal = 1.4142135623730951;
  constexpr std::array<Cell, 8> directions{{{1, 0}, {0, 1}, {-1, 0}, {0, -1},
                                           {1, 1}, {-1, 1}, {-1, -1}, {1, -1}}};
  const int width = grid.width();
  const auto index = [width](Cell c) { return c.y * width + c.x; };
  const auto heuristic = [&](Cell c) {
    const int x = std::abs(c.x - goal.x), y = std::abs(c.y - goal.y);
    return astar ? std::max(x, y) + (diagonal - 1) * std::min(x, y) : 0.;
  };
  const int count = width * grid.height();
  std::vector<double> costs(count, std::numeric_limits<double>::infinity());
  std::vector<int> parent(count, -1);
  using Entry = std::tuple<double, double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  costs[index(start)] = 0;
  queue.emplace(heuristic(start), 0., index(start));
  while (!queue.empty()) {
    const auto [priority, cost, id] = queue.top();
    (void)priority;
    queue.pop();
    if (cost != costs[id]) continue;
    ++result.expanded;
    const Cell cell{id % width, id / width};
    if (cell == goal) {
      for (int at = id; at != -1; at = parent[at])
        result.cells.push_back({at % width, at / width});
      std::reverse(result.cells.begin(), result.cells.end());
      result.length = cost * grid.resolution();
      break;
    }
    for (Cell move : directions) {
      const Cell next{cell.x + move.x, cell.y + move.y};
      if (!grid.free(next)) continue;
      const bool across = move.x && move.y;
      if (across && (!grid.free({next.x, cell.y}) || !grid.free({cell.x, next.y}))) continue;
      const int next_id = index(next);
      const double next_cost = cost + (across ? diagonal : 1);
      if (next_cost + 1e-12 >= costs[next_id]) continue;
      parent[next_id] = id;
      costs[next_id] = next_cost;
      queue.emplace(next_cost + heuristic(next), next_cost, next_id);
    }
  }
  return result;
}
std::vector<Point> waypoints(const Grid &grid, const Plan &plan) {
  std::vector<Point> result;
  for (std::size_t i = 0; i < plan.cells.size(); ++i) {
    if (i > 0 && i + 1 < plan.cells.size()) {
      const auto a = plan.cells[i - 1], b = plan.cells[i], c = plan.cells[i + 1];
      if (b.x - a.x == c.x - b.x && b.y - a.y == c.y - b.y) continue;
    }
    result.push_back(grid.center(plan.cells[i]));
  }
  return result;
}

const char *label(Status status) {
  switch (status) {
    case Status::idle: return "idle";
    case Status::tracking: return "tracking";
    case Status::reached: return "reached";
    case Status::blocked: return "blocked";
    case Status::stale: return "stale";
    case Status::proximity: return "proximity";
  }
  return "unknown";
}
CommandGuard::CommandGuard(double timeout, double max_v, double max_w)
    : timeout_(timeout), max_v_(max_v), max_w_(max_w) {
  if (!positive(timeout) || !positive(max_v) || !positive(max_w))
    throw std::invalid_argument("invalid command guard limits");
}
bool CommandGuard::accept(Twist command, double stamp, double now, double received, bool planar) {
  // Clock callbacks can arrive in a different DDS order. Allow up to two 2 ms physics ticks of
  // future stamp skew, but publish zero until simulation time catches up.
  armed_ = planar && valid(command) && command.v >= 0 && command.v <= max_v_ &&
      std::abs(command.w) <= max_w_ && stamp > 0 && stamp > stamp_ &&
      std::isfinite(now) && stamp <= now + .0041 && now - stamp <= timeout_ &&
      std::isfinite(received) && received >= 0;
  if (armed_) {
    stamp_ = stamp;
    received_ = received;
    command_ = command;
  }
  return armed_;
}
Twist CommandGuard::output(double now, double wall_now) const {
  return armed_ && fresh(now, stamp_, timeout_) && fresh(wall_now, received_, timeout_) ?
      command_ : Twist{};
}
Controller::Controller(Tuning tuning) : tuning_(tuning) {
  for (double value : {tuning.max_v, tuning.max_w, tuning.distance_gain, tuning.heading_gain,
                       tuning.tolerance, tuning.linear_accel, tuning.angular_accel,
                       tuning.state_timeout, tuning.scan_timeout, tuning.stop_distance})
    if (!positive(value)) throw std::invalid_argument("invalid control tuning");
}
void Controller::set_path(std::vector<Point> path) {
  if (std::any_of(path.begin(), path.end(), [](Point p) { return !valid(p); }))
    throw std::invalid_argument("invalid path");
  path_ = std::move(path);
  target_ = 0;
  previous_ = {};
  last_.reset();
}
Command Controller::stop(Status reason) {
  previous_ = {};
  last_.reset();
  return {{}, reason};
}
Command Controller::step(Pose p, double now, double state_stamp, double scan_stamp, double range) {
  if (path_.empty()) return stop(Status::blocked);
  if (!valid(p) || !std::isfinite(now) || (last_ && now < *last_) ||
      !fresh(now, state_stamp, tuning_.state_timeout) || !fresh(now, scan_stamp, tuning_.scan_timeout) ||
      std::isnan(range) || range < 0) return stop(Status::stale);
  if (range < tuning_.stop_distance) return stop(Status::proximity);
  while (target_ < path_.size() && distance({p.x, p.y}, path_[target_]) <= tuning_.tolerance)
    ++target_;
  if (target_ == path_.size()) return stop(Status::reached);
  const Point error = local(path_[target_], p);
  const double heading = std::atan2(error.y, error.x);
  const double v = std::abs(heading) > .65 ? 0 :
      std::min(tuning_.max_v, tuning_.distance_gain * std::hypot(error.x, error.y)) *
      std::cos(heading);
  const double w = std::clamp(tuning_.heading_gain * heading, -tuning_.max_w, tuning_.max_w);
  const double dt = last_ ? std::min(now - *last_, .1) : .02;
  last_ = now;
  previous_ = {std::clamp(v, previous_.v - tuning_.linear_accel * dt,
                              previous_.v + tuning_.linear_accel * dt),
               std::clamp(w, previous_.w - tuning_.angular_accel * dt,
                             previous_.w + tuning_.angular_accel * dt)};
  return {previous_, Status::tracking};
}
}  // namespace mobile
