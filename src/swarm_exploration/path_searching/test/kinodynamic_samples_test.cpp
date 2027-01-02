#include <path_searching/kinodynamic_astar.h>
#include <cstdlib>
#include <iostream>

// Built with -fno-access-control for this test only, to replay paths without a map.
using c2_expl::KinodynamicAstar;
using c2_expl::PathNode;
using Eigen::Vector3d;

static void check(bool ok, const char* label) {
  if (!ok) {
    std::cerr << "FAIL " << label << '\n';
    std::exit(1);
  }
  std::cout << "PASS " << label << '\n';
}

int main() {
  KinodynamicAstar search;
  search.allocate_num_ = 0;
  search.phi_.setIdentity();
  search.start_vel_ = Vector3d(0.97, 1.65, -0.03);
  PathNode nodes[6];
  nodes[0].parent = nullptr;
  nodes[0].state << 0, 0, 0, search.start_vel_;
  search.path_nodes_.push_back(nodes);
  const Vector3d inputs[] = {{1.90, -1.79, -0.38}, {-1, 1, 0}, {-1, 0, 0},
                             {0, 0, 0}, {0, -2, 0}};
  Vector3d velocity = search.start_vel_;
  for (int i = 1; i <= 5; ++i) {
    auto& node = nodes[i];
    node.parent = &nodes[i - 1];
    node.duration = i == 1 ? 0.4 : 0.8;
    node.input = inputs[i - 1];
    search.stateTransit(node.parent->state, node.state, node.input, node.duration);
    velocity += node.input * node.duration;
    search.path_nodes_.push_back(&node);
    if (i != 1 && i != 5) continue;
    double dt = 0.25;
    std::vector<Vector3d> points, derivatives;
    search.getSamples(dt, points, derivatives);
    check(derivatives.size() == 4 && derivatives[0].isApprox(search.start_vel_),
          "initial velocity");
    check(derivatives[1].isApprox(velocity),
          i == 1 ? "one edge terminal velocity" : "horizon terminal velocity");
    check(derivatives[2].isApprox(inputs[0]) && derivatives[3].isApprox(node.input),
          "initial and terminal accelerations");
    check(points.back().isApprox(node.state.head<3>()), "last position");
  }

  search.is_shot_succ_ = true;
  search.t_shot_ = 1.0;
  search.coef_shot_ = Eigen::MatrixXd::Zero(3, 4);
  search.coef_shot_.col(0) = nodes[5].state.head<3>();
  search.coef_shot_.col(1) = velocity;
  search.coef_shot_.col(2) = -0.5 * velocity;
  search.end_vel_.setZero();
  double dt = 0.25;
  std::vector<Vector3d> points, derivatives;
  search.getSamples(dt, points, derivatives);
  check(derivatives.size() == 4 && derivatives[1].isZero() &&
        derivatives[3].isApprox(-velocity), "successful shot uses polynomial boundary");
}
