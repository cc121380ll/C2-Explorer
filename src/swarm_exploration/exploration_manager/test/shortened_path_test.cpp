// Run from exploration_manager with Eigen 3 installed:
// c++ -std=c++14 -I/usr/include/eigen3 test/shortened_path_test.cpp -o /tmp/test_shortened_path
#include "../src/shortened_path.h"
#include <iostream>

using Eigen::Vector3d;
using c2_expl::detail::finishShortenedPath;
using Path = std::vector<Vector3d>;

int main() {
  const Vector3d origin = Vector3d::Zero();
  Path empty;
  if (finishShortenedPath(empty, origin)) return 1;

  // Two endpoints from the failing Noetic and Humble replays of the same input.
  for (double distance : {0.0, 0.000518084766127333, 0.0004054034818691632,
                          0.0007929915547399764, 0.001}) {
    Path path{origin};
    if (finishShortenedPath(path, Vector3d(distance, 0, 0)) || path.size() != 1) return 2;
  }

  for (double distance : {0.001001, 0.00205, 1.0}) {
    const Vector3d goal(distance, 0, 0);
    Path path{origin};
    if (!finishShortenedPath(path, goal) || path != Path{origin, 0.5 * goal, goal}) return 3;
  }
  // A retained intermediate point remains valid when only the goal is redundant.
  const Vector3d corner(0, 2, 0), goal(1, 2, 0);
  Path path{origin, corner};
  if (!finishShortenedPath(path, corner) || path != Path{origin, 0.5 * corner, corner}) return 4;
  path = {origin, corner};
  if (!finishShortenedPath(path, goal) || path != Path{origin, corner, goal}) return 5;
  std::cout << "shortened path regression passed\n";
}
