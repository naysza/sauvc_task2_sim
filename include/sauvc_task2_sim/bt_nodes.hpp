#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/behavior_tree.h"

namespace sauvc_task2 {

inline double bb_get_double(BT::Blackboard::Ptr bb, const std::string& key,
                            double fallback = 0.0) {
  double value = fallback;
  (void)bb->get(key, value);
  return value;
}

inline bool bb_get_bool(BT::Blackboard::Ptr bb, const std::string& key,
                        bool fallback = false) {
  bool value = fallback;
  (void)bb->get(key, value);
  return value;
}

inline std::string bb_get_string(BT::Blackboard::Ptr bb, const std::string& key,
                                 const std::string& fallback = "") {
  std::string value = fallback;
  (void)bb->get(key, value);
  return value;
}

inline void bb_set(BT::Blackboard::Ptr bb, const std::string& key, double value) {
  bb->set(key, value);
}

inline void bb_set(BT::Blackboard::Ptr bb, const std::string& key, bool value) {
  bb->set(key, value);
}

inline void bb_set(BT::Blackboard::Ptr bb, const std::string& key,
                   const std::string& value) {
  bb->set(key, value);
}

class DiveToDepth : public BT::StatefulActionNode {
public:
  DiveToDepth(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("target_depth", "Target depth in metres"),
      BT::InputPort<double>("depth_tol", "Acceptable depth error in metres"),
      BT::InputPort<double>("timeout_sec", "Maximum dive time"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::chrono::steady_clock::time_point start_time_;
};

class SearchTargetZone : public BT::StatefulActionNode {
public:
  SearchTargetZone(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("search_yaw_speed", "Yaw command during search"),
      BT::InputPort<double>("search_surge_speed", "Forward command during search"),
      BT::InputPort<double>("timeout_sec", "Maximum search time"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::chrono::steady_clock::time_point start_time_;
};

class SelectTargetDrum : public BT::SyncActionNode {
public:
  SelectTargetDrum(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<bool>("prefer_pinger", "Prefer pinger drum over blue drum"),
    };
  }

  BT::NodeStatus tick() override;
};

class AlignAboveDrum : public BT::StatefulActionNode {
public:
  AlignAboveDrum(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("offset_tol_px", "Visual alignment tolerance in pixels"),
      BT::InputPort<double>("range_tol_m", "Range tolerance in metres"),
      BT::InputPort<double>("target_range_m", "Desired drum range in metres"),
      BT::InputPort<double>("visual_yaw_kp", "Yaw gain for visual offset"),
      BT::InputPort<double>("visual_surge_kp", "Surge gain for visual range"),
      BT::InputPort<double>("pinger_yaw_kp", "Yaw gain for acoustic bearing"),
      BT::InputPort<double>("timeout_sec", "Maximum alignment time"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::chrono::steady_clock::time_point start_time_;
};

class DropBall : public BT::StatefulActionNode {
public:
  DropBall(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("hold_sec", "How long to command the dropper"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::chrono::steady_clock::time_point start_time_;
};

class VerifyBallDropped : public BT::StatefulActionNode {
public:
  VerifyBallDropped(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("timeout_sec", "Maximum verification time"),
    };
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  std::chrono::steady_clock::time_point start_time_;
};

inline void registerNodes(BT::BehaviorTreeFactory& factory) {
  factory.registerNodeType<DiveToDepth>("DiveToDepth");
  factory.registerNodeType<SearchTargetZone>("SearchTargetZone");
  factory.registerNodeType<SelectTargetDrum>("SelectTargetDrum");
  factory.registerNodeType<AlignAboveDrum>("AlignAboveDrum");
  factory.registerNodeType<DropBall>("DropBall");
  factory.registerNodeType<VerifyBallDropped>("VerifyBallDropped");
}

}  // namespace sauvc_task2
