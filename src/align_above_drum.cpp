#include "sauvc_task2_sim/bt_nodes.hpp"

namespace sauvc_task2 {

BT::NodeStatus AlignAboveDrum::onStart() {
  start_time_ = std::chrono::steady_clock::now();
  return onRunning();
}

BT::NodeStatus AlignAboveDrum::onRunning() {
  auto bb = config().blackboard;
  const double timeout = getInput<double>("timeout_sec").value_or(35.0);
  const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

  if (elapsed > timeout) {
    bb_set(bb, "mission_status", std::string("ABORT: target alignment timeout"));
    bb_set(bb, "cmd_surge", 0.0);
    bb_set(bb, "cmd_sway", 0.0);
    bb_set(bb, "cmd_yaw", 0.0);
    return BT::NodeStatus::FAILURE;
  }

  const bool drum_visible = bb_get_bool(bb, "drum_visible", false);
  const bool pinger_detected = bb_get_bool(bb, "pinger_detected", false);
  const std::string target_mode = bb_get_string(bb, "target_mode", "");

  const double offset_tol = getInput<double>("offset_tol_px").value_or(18.0);
  const double range_tol = getInput<double>("range_tol_m").value_or(0.12);
  const double target_range = getInput<double>("target_range_m").value_or(0.55);
  const double visual_yaw_kp = getInput<double>("visual_yaw_kp").value_or(0.004);
  const double visual_surge_kp = getInput<double>("visual_surge_kp").value_or(0.45);
  const double pinger_yaw_kp = getInput<double>("pinger_yaw_kp").value_or(0.020);

  if (drum_visible) {
    const double offset_x = bb_get_double(bb, "drum_offset_x", 0.0);
    const double offset_y = bb_get_double(bb, "drum_offset_y", 0.0);
    const double range = bb_get_double(bb, "drum_range", target_range);
    const double range_error = range - target_range;

    bb_set(bb, "cmd_yaw", std::clamp(visual_yaw_kp * offset_x, -0.45, 0.45));
    bb_set(bb, "cmd_sway", std::clamp(-0.003 * offset_y, -0.25, 0.25));
    bb_set(bb, "cmd_surge", std::clamp(visual_surge_kp * range_error, -0.30, 0.30));
    bb_set(bb, "mission_status", std::string("RUNNING: visual drum alignment"));

    if (std::abs(offset_x) <= offset_tol &&
        std::abs(offset_y) <= offset_tol &&
        std::abs(range_error) <= range_tol) {
      bb_set(bb, "cmd_yaw", 0.0);
      bb_set(bb, "cmd_sway", 0.0);
      bb_set(bb, "cmd_surge", 0.0);
      bb_set(bb, "mission_status", std::string("RUNNING: target aligned"));
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  if (target_mode == "PINGER_RED" && pinger_detected) {
    const double bearing = bb_get_double(bb, "pinger_bearing_deg", 0.0);
    bb_set(bb, "cmd_yaw", std::clamp(pinger_yaw_kp * bearing, -0.45, 0.45));
    bb_set(bb, "cmd_surge", 0.10);
    bb_set(bb, "cmd_sway", 0.0);
    bb_set(bb, "mission_status", std::string("RUNNING: acoustic pinger alignment"));
    return BT::NodeStatus::RUNNING;
  }

  bb_set(bb, "mission_status", std::string("ABORT: selected target lost"));
  return BT::NodeStatus::FAILURE;
}

void AlignAboveDrum::onHalted() {
  auto bb = config().blackboard;
  bb_set(bb, "cmd_surge", 0.0);
  bb_set(bb, "cmd_sway", 0.0);
  bb_set(bb, "cmd_yaw", 0.0);
}

}  // namespace sauvc_task2
