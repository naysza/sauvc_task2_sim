#include "sauvc_task2_sim/bt_nodes.hpp"

namespace sauvc_task2 {

BT::NodeStatus DiveToDepth::onStart() {
  start_time_ = std::chrono::steady_clock::now();
  return onRunning();
}

BT::NodeStatus DiveToDepth::onRunning() {
  auto bb = config().blackboard;
  const double depth = bb_get_double(bb, "depth", 0.0);
  const double target = getInput<double>("target_depth").value_or(1.0);
  const double tol = getInput<double>("depth_tol").value_or(0.10);
  const double timeout = getInput<double>("timeout_sec").value_or(20.0);

  const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();
  if (elapsed > timeout) {
    bb_set(bb, "mission_status", std::string("ABORT: dive timeout"));
    bb_set(bb, "cmd_heave", 0.0);
    return BT::NodeStatus::FAILURE;
  }

  const double error = target - depth;
  const double heave = std::clamp(1.2 * error, -0.8, 0.8);
  bb_set(bb, "cmd_heave", heave);
  bb_set(bb, "cmd_surge", 0.0);
  bb_set(bb, "cmd_sway", 0.0);
  bb_set(bb, "cmd_yaw", 0.0);

  if (std::abs(error) <= tol) {
    bb_set(bb, "cmd_heave", 0.0);
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void DiveToDepth::onHalted() {
  bb_set(config().blackboard, "cmd_heave", 0.0);
}

}  // namespace sauvc_task2
