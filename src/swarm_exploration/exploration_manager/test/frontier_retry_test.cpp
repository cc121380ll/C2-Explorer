#include "../include/exploration_manager/frontier_retry.h"
#include <cstdlib>
#include <iostream>

using c2_expl::FrontierRetry;
static void check(bool ok, const char* name) {
  if (!ok) { std::cerr << "FAIL " << name << '\n'; std::exit(1); }
  std::cout << "PASS " << name << '\n';
}

int main() {
  FrontierRetry retry;
  int executing = 37;
  bool safe = true;
  auto active = [&](int id) { return id == executing; };
  auto clear = [&] { return safe; };
  auto attempt = [&](double t = 1., int id = 37, bool avoiding = false) {
    return retry.consume(id, t, t + 0.2, 2., avoiding, active, clear);
  };
  check(!attempt(), "initial planning");
  retry.failed(false, true, 37);
  check(!attempt(), "unrelated failure");
  retry.failed(true, false, 37);
  check(!attempt(), "no prior moving plan");
  retry.failed(true, true, 37);
  check(attempt(), "same active motion");
  check(!attempt(), "single use");
  retry.failed(true, true, 37);
  executing = 0;
  check(!attempt(), "revoked");
  executing = 37;
  retry.failed(true, true, 37);
  check(!attempt(1., 38), "different planner trajectory");
  retry.failed(true, true, 37);
  check(!attempt(2.), "finished");
  retry.failed(true, true, 37);
  check(!attempt(1.9), "insufficient coverage");
  retry.failed(true, true, 37);
  check(!attempt(-0.1), "not started");
  retry.failed(true, true, 37);
  check(!attempt(1., 37, true), "collision replan");
  retry.failed(true, true, 37);
  safe = false;
  check(!attempt(), "collision detected during retry");
  safe = true;
  bool motion = true;
  for (double t : {1.0, 1.5, 1.8, 1.9}) {
    retry.failed(true, motion, 37);
    motion = attempt(t);
    check(motion == (t <= 1.8), "consecutive failures recheck coverage");
  }
  retry.failed(true, motion, 37);
  check(!attempt(), "no revival after invalidation");
}
