#include "sauvc_task2_sim/bt_nodes.hpp"

namespace sauvc_task2 {

BT::NodeStatus DropBall::onStart() {
  start_time_ = std::chrono::steady_clock::now();
  bb_set(config().blackboard, "drop_ball_cmd", true);
  bb_set(config().blackboard, "mission_status", std::string("RUNNING: dropping ball"));
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus DropBall::onRunning() {
  auto bb = config().blackboard;
  const double hold_sec = getInput<double>("hold_sec").value_or(1.5);
  const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

  bb_set(bb, "cmd_surge", 0.0);
  bb_set(bb, "cmd_sway", 0.0);
  bb_set(bb, "cmd_yaw", 0.0);
  bb_set(bb, "cmd_heave", 0.0);
  bb_set(bb, "drop_ball_cmd", true);

  if (elapsed >= hold_sec) {
    bb_set(bb, "drop_ball_cmd", false);
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void DropBall::onHalted() {
  bb_set(config().blackboard, "drop_ball_cmd", false);
}

}  // namespace sauvc_task2
