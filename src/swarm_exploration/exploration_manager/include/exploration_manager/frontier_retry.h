#pragma once

namespace c2_expl {

// A failed frontier lookup did not replace the last published spline.
// This token belongs to one PLAN_TRAJ attempt, never to DroneState.
class FrontierRetry {
 public:
  void failed(bool unreachable, bool from_motion, int published_id) {
    pending_id_ = unreachable && from_motion ? published_id : 0;
  }

  bool pending() const { return pending_id_ != 0; }

  template <typename Active, typename Safe>
  bool consume(int current_id, double elapsed, double handover, double duration,
      bool collision_replan, Active active, Safe safe) {
    const int expected = pending_id_;
    pending_id_ = 0;
    return expected != 0 && current_id == expected && !collision_replan &&
           elapsed >= 0.0 && elapsed < duration && handover <= duration &&
           active(expected) && safe();
  }

 private:
  int pending_id_ = 0;
};

}  // namespace c2_expl
