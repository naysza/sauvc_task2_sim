#include "sauvc_task2_sim/bt_nodes.hpp"

namespace sauvc_task2 {

BT::NodeStatus SelectTargetDrum::tick() {
  auto bb = config().blackboard;
  const bool prefer_pinger = getInput<bool>("prefer_pinger").value_or(true);
  const bool pinger_detected = bb_get_bool(bb, "pinger_detected", false);
  const bool drum_visible = bb_get_bool(bb, "drum_visible", false);
  const std::string color = bb_get_string(bb, "drum_color", "unknown");

  if (prefer_pinger && pinger_detected) {
    bb_set(bb, "target_mode", std::string("PINGER_RED"));
    bb_set(bb, "target_score", 50.0);
    bb_set(bb, "mission_status", std::string("RUNNING: selected pinger red drum"));
    return BT::NodeStatus::SUCCESS;
  }

  if (drum_visible && color == "blue") {
    bb_set(bb, "target_mode", std::string("BLUE_VISUAL"));
    bb_set(bb, "target_score", 30.0);
    bb_set(bb, "mission_status", std::string("RUNNING: selected blue drum"));
    return BT::NodeStatus::SUCCESS;
  }

  if (drum_visible && color == "red") {
    bb_set(bb, "target_mode", std::string("RED_VISUAL"));
    bb_set(bb, "target_score", 10.0);
    bb_set(bb, "mission_status", std::string("RUNNING: selected visible red drum"));
    return BT::NodeStatus::SUCCESS;
  }

  bb_set(bb, "mission_status", std::string("ABORT: no target drum selectable"));
  return BT::NodeStatus::FAILURE;
}

}  // namespace sauvc_task2
