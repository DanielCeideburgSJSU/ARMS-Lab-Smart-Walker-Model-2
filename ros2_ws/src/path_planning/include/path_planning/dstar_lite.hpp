#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace path_planning
{

using Coord = std::pair<int, int>;

class DStarLite
{
public:
  using Key = std::pair<double, double>;
  static constexpr double INF = std::numeric_limits<double>::infinity();

  // `blocked` is a dense row-major occupancy array of width*height cells
  // (index = y * width + x, nonzero = blocked). An empty vector means all
  // cells are free.
  DStarLite(
    int width,
    int height,
    Coord start,
    Coord goal,
    const std::vector<uint8_t> & blocked = {});

  void compute_shortest_path(std::size_t step_budget = 0);
  void move_start(const Coord & new_start);
  void update_obstacle(const Coord & cell, bool blocked = true);
  std::vector<Coord> get_shortest_path(std::size_t max_len = 0) const;

private:
  struct OpenEntry
  {
    Key key;
    Coord cell;

    bool operator>(const OpenEntry & other) const noexcept
    {
      return key > other.key;
    }
  };

  std::size_t idx(const Coord & c) const
  {
    return static_cast<std::size_t>(c.second) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(c.first);
  }
  bool in_bounds(const Coord & c) const;
  bool traversable(const Coord & c) const;
  double edge_cost(const Coord & u, const Coord & v) const;
  double heuristic(const Coord & a, const Coord & b) const;
  Key calc_key(const Coord & u) const;

  void push_open(const Coord & u, const Key & key);
  bool top_valid(OpenEntry & out);
  bool pop_valid(OpenEntry & out);
  void update_vertex(const Coord & u);

  int width_;
  int height_;
  Coord start_;
  Coord last_;
  Coord goal_;

  // Dense per-cell state (index = y * width_ + x). Flat vectors instead of
  // hash maps: no rehashing/allocation in the hot loop and cache-friendly.
  std::vector<uint8_t> blocked_;
  std::vector<double> g_;
  std::vector<double> rhs_;
  std::vector<Key> entry_key_;      // last key pushed for the cell
  std::vector<uint8_t> entry_open_; // nonzero while the cell's entry is valid

  std::priority_queue<OpenEntry, std::vector<OpenEntry>, std::greater<OpenEntry>> open_;
  double km_;
};

}  // namespace path_planning
