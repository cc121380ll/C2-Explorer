#pragma once

#include <Eigen/Core>
#include <vector>

namespace c2_expl {
namespace detail {

// The last retained waypoint can already coincide with the A* goal.
// A zero-segment path cannot be passed to the polynomial solver.
inline bool finishShortenedPath(std::vector<Eigen::Vector3d>& tour,
                                const Eigen::Vector3d& goal) {
  if (tour.empty()) return false;
  if ((goal - tour.back()).norm() > 1e-3) tour.push_back(goal);
  if (tour.size() == 2)
    tour.insert(tour.begin() + 1, 0.5 * (tour[0] + tour[1]));
  return tour.size() >= 3;
}

}  // namespace detail
}  // namespace c2_expl
