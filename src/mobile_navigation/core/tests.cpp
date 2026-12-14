// SPDX-License-Identifier: MIT
#include "navigation.hpp"

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace mobile;
namespace {
void require(bool result, const char *message) {
  if (!result) throw std::runtime_error(message);
}
void near(double actual, double expected, double tolerance = 1e-9) {
  require(std::abs(actual - expected) < tolerance, "values differ");
}
void rejects(const std::function<void()> &action) {
  try { action(); } catch (const std::invalid_argument &) { return; }
  throw std::runtime_error("expected invalid_argument");
}
Grid grid(std::vector<Rect> obstacles = {}) { return {{0, 0, 8, 8}, .25, .22, obstacles}; }
void valid_path(const Grid &g, const Plan &p) {
  require(!p.cells.empty(), "path empty");
  for (std::size_t i = 0; i < p.cells.size(); ++i) {
    const Cell b = p.cells[i];
    require(g.free(b), "occupied path cell");
    if (!i) continue;
    const Cell a = p.cells[i - 1];
    require(std::abs(a.x - b.x) <= 1 && std::abs(a.y - b.y) <= 1 && !(a == b),
            "nonadjacent path cells");
    require(g.free({a.x, b.y}) && g.free({b.x, a.y}), "corner cut");
  }
}
}
int main() {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<std::pair<std::string, std::function<void()>>> cases{
    {"straight", [] { const auto p = advance({}, body_motion({4, 4}, .1, .3), 2);
                      near(p.x, .8); near(p.y, 0); near(p.yaw, 0); }},
    {"rotation", [] { const auto p = advance({}, body_motion({-1, 1}, .1, .2), 1);
                      near(p.x, 0); near(p.yaw, 1); }},
    {"circular", [] { const auto p = advance({}, {1, 1}, pi / 2);
                      near(p.x, 1); near(p.y, 1); near(p.yaw, pi / 2); }},
    {"stationary", [] { const auto p = advance({1, 2, .3}, {}, 10);
                         near(p.x, 1); near(p.y, 2); near(p.yaw, .3); }},
    {"reverse and wheel round-trip", [] {
      const auto wheels = wheel_motion({-.5, -.4}, .08, .34);
      require(wheels.left < 0 && wheels.right < 0, "wheel signs");
      const auto u = body_motion(wheels, .08, .34);
      near(u.v, -.5); near(u.w, -.4); near(advance({}, u, 1).x, -.4867729279);
    }},
    {"wrap and local coordinates", [] {
      near(angle(pi), -pi); near(angle(-4 * pi - .5), -.5);
      near(advance({0, 0, pi - .1}, {0, .3}, 1).yaw, -pi + .2);
      const auto p = local({2, 4}, {2, 3, pi / 2}); near(p.x, 1); near(p.y, 0);
    }},
    {"invalid kinematics", [=] {
      rejects([] { body_motion({1, 1}, 0, .2); });
      rejects([] { wheel_motion({}, .08, -1); });
      rejects([=] { advance({}, {nan, 0}, 1); });
      rejects([] { advance({}, {}, -1); });
    }},
    {"EKF motion and heading correction across wrap", [] {
      Ekf f({0, 0, pi - .03});
      require(f.predict({}, 1) && f.predict({.5, .1}, 1.1), "prediction");
      require(f.pose().x < -.049, "backwards world displacement");
      const double before = f.covariance()[2][2];
      require(f.correct_yaw(-pi + .03, .001, 1.1), "wrapped correction");
      require(std::abs(angle(f.pose().yaw - (-pi + .03))) < .009, "yaw residual");
      require(f.covariance()[2][2] < before, "posterior yaw variance did not decrease");
    }},
    {"EKF invalid, stale, duplicate and outlier input", [=] {
      Ekf f;
      require(!f.correct_yaw(0, .01, 0), "IMU before clock anchor");
      require(f.predict({}, 1), "anchor");
      require(!f.predict({nan, 0}, 1.1) && !f.predict({}, .9), "invalid wheel accepted");
      require(!f.correct_yaw(0, .01, .9) && !f.correct_yaw(0, -1, 1) &&
              !f.correct_yaw(0, .01, 1.01) && !f.correct_yaw(nan, .01, 1), "bad IMU accepted");
      require(!f.correct_yaw(2, .001, 1), "outlier accepted");
      require(f.predict({}, 1.05) && f.correct_yaw(0, .01, 1.05), "valid IMU");
      require(!f.correct_yaw(0, .01, 1.05), "duplicate IMU");
    }},
    {"EKF covariance PSD and dropout recovery", [] {
      Ekf f;
      f.predict({}, 0);
      for (int i = 1; i <= 300; ++i) {
        require(f.predict({.4, .27}, i * .05), "prediction during dropout");
        if (i % 2 == 0 && (i < 100 || i > 200))
          require(f.correct_yaw(.27 * i * .05, .0025, i * .05), "IMU rejected");
        const auto p = f.covariance();
        for (int a = 0; a < 3; ++a) {
          require(p[a][a] >= 0, "negative diagonal");
          for (int b = a + 1; b < 3; ++b) {
            near(p[a][b], p[b][a]);
            require(p[a][a] * p[b][b] - p[a][b] * p[a][b] >= -1e-12, "negative minor");
          }
        }
        const double det = p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[1][2]) -
            p[0][1] * (p[0][1] * p[2][2] - p[1][2] * p[0][2]) +
            p[0][2] * (p[0][1] * p[1][2] - p[1][1] * p[0][2]);
        require(det >= -1e-12, "negative determinant");
      }
      const auto before = f.pose();
      require(f.predict({1, 0}, 17), "re-anchor");
      near(f.pose().x, before.x);
    }},
    {"A* empty, deterministic and optimal against Dijkstra", [] {
      const auto g = grid();
      const auto a = search(g, {4, 4}, {26, 25});
      const auto d = search(g, {4, 4}, {26, 25}, false);
      valid_path(g, a); valid_path(g, d); near(a.length, d.length);
      require(a.expanded < d.expanded, "heuristic did not reduce expansions");
      require(a.cells == search(g, {4, 4}, {26, 25}).cells, "nondeterministic path");
      require(waypoints(g, a).size() < a.cells.size(), "no collinear waypoints removed");
      require(search(g, {4, 4}, {4, 4}).cells.size() == 1, "same cell");
    }},
    {"A* obstacle and narrow passage", [] {
      const auto g = grid({{3.75, 0, 4.25, 3}, {3.75, 4.3, 4.25, 8}});
      const auto a = search(g, {4, 7}, {26, 23});
      valid_path(g, a); near(a.length, search(g, {4, 7}, {26, 23}, false).length);
      for (Cell c : a.cells) if (c.x >= 15 && c.x <= 16)
        require(g.center(c).y > 3.3 && g.center(c).y < 4, "left the passage");
    }},
    {"A* blocked, out of bounds and no corner cutting", [] {
      const auto g = grid({{3.75, 0, 4.25, 8}});
      require(search(g, {4, 8}, {26, 23}).cells.empty(), "barrier crossed");
      require(search(g, {-1, 8}, {26, 23}).expanded == 0, "invalid start");
      require(search(g, {4, 8}, {16, 10}).expanded == 0, "occupied goal");
      require(!g.cell({8, 3}) && !g.cell({-1e-8, 3}) && !g.free({32, 1}), "boundary");
      const auto corner = grid({{2.28, 1.77, 2.47, 1.97}, {1.77, 2.28, 1.97, 2.47}});
      const auto route = search(corner, {6, 6}, {10, 10});
      valid_path(corner, route);
      require(route.length > std::sqrt(2.), "corner route is too short");
    }},
    {"controller acceleration, saturation and turning", [] {
      Controller c; c.set_path({{10, 0}});
      const auto first = c.step({}, 1, 1, 1, 5);
      require(first.twist.v > 0 && first.twist.v <= .0131, "initial acceleration");
      for (int i = 1; i <= 40; ++i) {
        const double t = 1 + i * .05;
        require(c.step({}, t, t, t, 5).twist.v <= .45, "linear saturation");
      }
      c.set_path({{0, 5}});
      const auto turn = c.step({}, 4, 4, 4, 5);
      near(turn.twist.v, 0); require(turn.twist.w > 0 && turn.twist.w <= 1.4, "turn");
    }},
    {"command watchdog validation and dual-clock timeout", [=] {
      CommandGuard guard(.28, .45, 1.4);
      require(guard.accept({.35, .8}, 2., 2., 5., true), "valid command rejected");
      near(guard.output(2.02, 5.02).v, .35);
      near(guard.output(2., 5.29).v, 0);
      near(guard.output(2.29, 5.03).w, 0);
      require(!guard.accept({.35, .8}, 2., 2., 5.03, true), "repeated stamp accepted");
      require(!guard.accept({nan, .8}, 2.05, 2.05, 5.05, true), "NaN accepted");
      require(!guard.accept({.5, .8}, 2.06, 2.06, 5.06, true), "overspeed accepted");
      require(!guard.accept({.3, .8}, 2.06, 2.06, 5.06, false), "nonplanar command accepted");
      require(!guard.accept({.3, .8}, 3.0, 2.06, 5.06, true), "future command accepted");
      require(guard.accept({.3, .8}, 2.063, 2.06, 5.06, true), "small clock skew rejected");
      near(guard.output(2.06, 5.06).v, 0);
      near(guard.output(2.07, 5.07).v, .3);
    }},
    {"controller fail-closed, resume and goal stop", [=] {
      Controller c; c.set_path({{1, 0}});
      require(c.step({}, 1, 1, 1, 5).status == Status::tracking, "initial tracking");
      for (const auto command : {c.step({}, 2, 1, 2, 5), c.step({}, 2, 2, 1, 5),
                                 c.step({}, 2, 2, 2, nan), c.step({nan, 0, 0}, 2, 2, 2, 5)}) {
        require(command.status == Status::stale, "invalid data did not stop");
        near(command.twist.v, 0); near(command.twist.w, 0);
      }
      require(c.step({}, 3, 3, 3, .4).status == Status::proximity, "obstacle stop");
      require(c.step({}, 4, 4, 4, 5).status == Status::tracking, "resume");
      require(c.step({.95, 0, 0}, 5, 5, 5, 5).status == Status::reached, "goal stop");
      c.set_path({});
      require(c.step({}, 6, 6, 6, 5).status == Status::blocked, "unreachable stop");
    }}
  };
  std::size_t failed = 0;
  for (const auto &[name, run] : cases) {
    try { run(); std::cout << "PASS " << name << '\n'; }
    catch (const std::exception &e) { ++failed; std::cerr << "FAIL " << name << " | " << e.what() << '\n'; }
  }
  std::cout << cases.size() - failed << '/' << cases.size() << " cases passed\n";
  return failed ? 1 : 0;
}
