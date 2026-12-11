#include "path_planning/dstar_lite.hpp"

#include <algorithm>
#include <cmath>

namespace path_planning
{

DStarLite::DStarLite(
  int width,
  int height,
  Coord start,
  Coord goal,
  const std::vector<uint8_t> & blocked)
: width_(std::max(1, width)),
  height_(std::max(1, height)),
  start_(start),
  last_(start),
  goal_(goal),
  km_(0.0)
{
  const std::size_t n = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
  blocked_.assign(n, 0);
  if (blocked.size() == n) {
    blocked_ = blocked;
  }
  g_.assign(n, INF);
  rhs_.assign(n, INF);
  entry_key_.assign(n, Key{0.0, 0.0});
  entry_open_.assign(n, 0);

  if (in_bounds(goal_)) {
    rhs_[idx(goal_)] = 0.0;
    push_open(goal_, calc_key(goal_));
  }
}

bool DStarLite::in_bounds(const Coord & c) const
{
  return c.first >= 0 && c.second >= 0 && c.first < width_ && c.second < height_;
}

bool DStarLite::traversable(const Coord & c) const
{
  return blocked_[idx(c)] == 0;
}

double DStarLite::edge_cost(const Coord & u, const Coord & v) const
{
  if (!traversable(u) || !traversable(v)) {
    return INF;
  }

  const int dx = std::abs(u.first - v.first);
  const int dy = std::abs(u.second - v.second);
  if (dx == 1 && dy == 1) {
    // Prevent diagonal corner-cutting: both flanking cells must be free
    const Coord a{u.first, v.second};
    const Coord b{v.first, u.second};
    if (!traversable(a) || !traversable(b)) {
      return INF;
    }
    return std::sqrt(2.0);
  }
  return 1.0;
}

double DStarLite::heuristic(const Coord & a, const Coord & b) const
{
  const int dx = std::abs(a.first - b.first);
  const int dy = std::abs(a.second - b.second);
  const double d = 1.0;
  const double d2 = std::sqrt(2.0);
  return d * static_cast<double>(dx + dy) + (d2 - 2.0 * d) * static_cast<double>(std::min(dx, dy));
}

DStarLite::Key DStarLite::calc_key(const Coord & u) const
{
  const std::size_t ui = idx(u);
  const double val = std::min(g_[ui], rhs_[ui]);
  return {val + heuristic(start_, u) + km_, val};
}

void DStarLite::push_open(const Coord & u, const Key & key)
{
  open_.push(OpenEntry{key, u});
  const std::size_t ui = idx(u);
  entry_key_[ui] = key;
  entry_open_[ui] = 1;
}

bool DStarLite::top_valid(OpenEntry & out)
{
  while (!open_.empty()) {
    const OpenEntry top = open_.top();
    const std::size_t ti = idx(top.cell);
    if (entry_open_[ti] != 0 && entry_key_[ti] == top.key) {
      out = top;
      return true;
    }
    open_.pop();
  }
  return false;
}

bool DStarLite::pop_valid(OpenEntry & out)
{
  while (!open_.empty()) {
    const OpenEntry top = open_.top();
    open_.pop();
    const std::size_t ti = idx(top.cell);
    if (entry_open_[ti] != 0 && entry_key_[ti] == top.key) {
      entry_open_[ti] = 0;
      out = top;
      return true;
    }
  }
  return false;
}

void DStarLite::update_vertex(const Coord & u)
{
  if (!in_bounds(u)) {
    return;
  }
  const std::size_t ui = idx(u);
  if (u != goal_) {
    // rhs(u) = min over successors of c(u,s) + g(s)
    double min_val = INF;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const Coord s{u.first + dx, u.second + dy};
        if (!in_bounds(s)) {
          continue;
        }
        const double c = edge_cost(u, s);
        if (c == INF) {
          continue;
        }
        const double val = g_[idx(s)] + c;
        if (val < min_val) {
          min_val = val;
        }
      }
    }
    rhs_[ui] = min_val;
  }

  entry_open_[ui] = 0;
  if (g_[ui] != rhs_[ui]) {
    push_open(u, calc_key(u));
  }
}

void DStarLite::compute_shortest_path(std::size_t step_budget)
{
  if (!in_bounds(start_)) {
    return;
  }

  std::size_t steps = 0;
  OpenEntry top{};

  while (top_valid(top)) {
    const std::size_t si = idx(start_);
    if (top.key >= calc_key(start_) && rhs_[si] == g_[si]) {
      break;
    }

    OpenEntry popped{};
    if (!pop_valid(popped)) {
      break;
    }
    const Coord u = popped.cell;
    const std::size_t ui = idx(u);

    if (popped.key < calc_key(u)) {
      push_open(u, calc_key(u));
    } else if (g_[ui] > rhs_[ui]) {
      g_[ui] = rhs_[ui];
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          update_vertex({u.first + dx, u.second + dy});
        }
      }
    } else {
      g_[ui] = INF;
      update_vertex(u);
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          update_vertex({u.first + dx, u.second + dy});
        }
      }
    }

    ++steps;
    if (step_budget > 0 && steps >= step_budget) {
      break;
    }
  }
}

void DStarLite::move_start(const Coord & new_start)
{
  if (!in_bounds(new_start)) {
    return;
  }
  km_ += heuristic(last_, new_start);
  last_ = new_start;
  start_ = new_start;
}

void DStarLite::update_obstacle(const Coord & cell, bool blocked)
{
  if (!in_bounds(cell)) {
    return;
  }
  const std::size_t ci = idx(cell);
  const bool was_blocked = blocked_[ci] != 0;
  if (blocked == was_blocked) {
    return;
  }
  blocked_[ci] = blocked ? 1 : 0;

  update_vertex(cell);
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      if (dx == 0 && dy == 0) {
        continue;
      }
      update_vertex({cell.first + dx, cell.second + dy});
    }
  }
}

std::vector<Coord> DStarLite::get_shortest_path(std::size_t max_len) const
{
  std::vector<Coord> path;
  path.push_back(start_);

  if (!in_bounds(start_) || !in_bounds(goal_) || !traversable(goal_)) {
    return path;
  }

  std::vector<uint8_t> visited(blocked_.size(), 0);
  Coord current = start_;
  visited[idx(current)] = 1;

  const std::size_t limit =
    max_len > 0 ? max_len : static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
  for (std::size_t i = 0; i < limit; ++i) {
    if (current == goal_) {
      return path;
    }

    Coord best_next = current;
    double best_val = INF;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const Coord s{current.first + dx, current.second + dy};
        if (!in_bounds(s)) {
          continue;
        }
        const double c = edge_cost(current, s);
        if (c == INF) {
          continue;
        }
        const double val = g_[idx(s)] + c;
        if (val < best_val) {
          best_val = val;
          best_next = s;
        }
      }
    }

    if (best_next == current || visited[idx(best_next)] != 0) {
      return path;
    }

    path.push_back(best_next);
    visited[idx(best_next)] = 1;
    current = best_next;
  }

  return path;
}

}  // namespace path_planning
