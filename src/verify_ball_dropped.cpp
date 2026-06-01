#include "sauvc_task2_sim/bt_nodes.hpp"

namespace sauvc_task2 {

BT::NodeStatus VerifyBallDropped::onStart() {
  start_time_ = std::chrono::steady_clock::now();
  return onRunning();
}

BT::NodeStatus VerifyBallDropped::onRunning() {
  auto bb = config().blackboard;
  const bool confirmed = bb_get_bool(bb, "drop_confirmed", false);
  const double timeout = getInput<double>("timeout_sec").value_or(8.0);
  const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

  if (confirmed) {
    const double score = bb_get_double(bb, "target_score", 0.0);
    bb_set(bb, "mission_status",
           std::string("SUCCESS: target acquisition complete, expected score ") +
               std::to_string(static_cast<int>(score)));
    return BT::NodeStatus::SUCCESS;
  }

  if (elapsed > timeout) {
    bb_set(bb, "mission_status", std::string("ABORT: drop not confirmed"));
    return BT::NodeStatus::FAILURE;
  }
  bb_set(bb, "mission_status", std::string("RUNNING: waiting for drop confirmation"));
  return BT::NodeStatus::RUNNING;
}

}  // namespace sauvc_task2
