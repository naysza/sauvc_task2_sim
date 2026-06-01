#include "sauvc_task2_sim/bt_nodes.hpp"

namespace sauvc_task2 {

BT::NodeStatus SearchTargetZone::onStart() {
  start_time_ = std::chrono::steady_clock::now();
  return onRunning();
}

BT::NodeStatus SearchTargetZone::onRunning() {
  auto bb = config().blackboard;
  const bool drum_visible = bb_get_bool(bb, "drum_visible", false);
  const bool pinger_detected = bb_get_bool(bb, "pinger_detected", false);
  const double timeout = getInput<double>("timeout_sec").value_or(45.0);

  const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();
  if (drum_visible || pinger_detected) {
    bb_set(bb, "cmd_surge", 0.0);
    bb_set(bb, "cmd_yaw", 0.0);
    return BT::NodeStatus::SUCCESS;
  }

  if (elapsed > timeout) {
    bb_set(bb, "mission_status", std::string("ABORT: target zone not found"));
    bb_set(bb, "cmd_surge", 0.0);
    bb_set(bb, "cmd_yaw", 0.0);
    return BT::NodeStatus::FAILURE;
  }

  const double yaw = getInput<double>("search_yaw_speed").value_or(0.20);
  const double surge = getInput<double>("search_surge_speed").value_or(0.10);
  bb_set(bb, "cmd_surge", surge);
  bb_set(bb, "cmd_yaw", yaw);
  bb_set(bb, "mission_status", std::string("RUNNING: searching target zone"));
  return BT::NodeStatus::RUNNING;
}

void SearchTargetZone::onHalted() {
  auto bb = config().blackboard;
  bb_set(bb, "cmd_surge", 0.0);
  bb_set(bb, "cmd_yaw", 0.0);
}

}  // namespace sauvc_task2
