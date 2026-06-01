#include <chrono>
#include <filesystem>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"

#include "sauvc_task2_sim/bt_nodes.hpp"

using namespace std::chrono_literals;

class Task2BtExecutor : public rclcpp::Node {
public:
  Task2BtExecutor() : Node("task2_bt_executor") {
    declare_parameter<std::string>("bt_xml_path", "");
    declare_parameter<double>("tick_rate_hz", 10.0);
    declare_parameter<double>("operational_depth", 1.0);

    const std::string xml_path = get_parameter("bt_xml_path").as_string();
    const double tick_rate = get_parameter("tick_rate_hz").as_double();
    const double operational_depth = get_parameter("operational_depth").as_double();

    if (xml_path.empty() || !std::filesystem::exists(xml_path)) {
      RCLCPP_FATAL(get_logger(), "Valid bt_xml_path parameter is required. Got: %s",
                   xml_path.c_str());
      rclcpp::shutdown();
      return;
    }

    sauvc_task2::registerNodes(factory_);
    tree_ = factory_.createTreeFromFile(xml_path);
    bb_ = tree_.rootBlackboard();
    initialise_blackboard(operational_depth);
    cout_logger_ = std::make_unique<BT::StdCoutLogger>(tree_);

    auto qos = rclcpp::SensorDataQoS();
    sub_depth_ = create_subscription<std_msgs::msg::Float64>(
        "/mock/depth", qos, [this](const std_msgs::msg::Float64::SharedPtr msg) {
          bb_->set("depth", msg->data);
        });
    sub_drum_visible_ = create_subscription<std_msgs::msg::Bool>(
        "/mock/drum_visible", qos, [this](const std_msgs::msg::Bool::SharedPtr msg) {
          bb_->set("drum_visible", msg->data);
        });
    sub_drum_color_ = create_subscription<std_msgs::msg::String>(
        "/mock/drum_color", qos, [this](const std_msgs::msg::String::SharedPtr msg) {
          bb_->set("drum_color", msg->data);
        });
    sub_drum_offset_x_ = create_subscription<std_msgs::msg::Float64>(
        "/mock/drum_offset_x", qos, [this](const std_msgs::msg::Float64::SharedPtr msg) {
          bb_->set("drum_offset_x", msg->data);
        });
    sub_drum_offset_y_ = create_subscription<std_msgs::msg::Float64>(
        "/mock/drum_offset_y", qos, [this](const std_msgs::msg::Float64::SharedPtr msg) {
          bb_->set("drum_offset_y", msg->data);
        });
    sub_drum_range_ = create_subscription<std_msgs::msg::Float64>(
        "/mock/drum_range", qos, [this](const std_msgs::msg::Float64::SharedPtr msg) {
          bb_->set("drum_range", msg->data);
        });
    sub_pinger_detected_ = create_subscription<std_msgs::msg::Bool>(
        "/mock/pinger_detected", qos, [this](const std_msgs::msg::Bool::SharedPtr msg) {
          bb_->set("pinger_detected", msg->data);
        });
    sub_pinger_bearing_ = create_subscription<std_msgs::msg::Float64>(
        "/mock/pinger_bearing_deg", qos,
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          bb_->set("pinger_bearing_deg", msg->data);
        });
    sub_drop_confirmed_ = create_subscription<std_msgs::msg::Bool>(
        "/mock/drop_confirmed", qos, [this](const std_msgs::msg::Bool::SharedPtr msg) {
          bb_->set("drop_confirmed", msg->data);
        });

    pub_cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>("/mission/cmd_vel", 10);
    pub_drop_ball_ = create_publisher<std_msgs::msg::Bool>("/mission/drop_ball", 10);
    pub_status_ = create_publisher<std_msgs::msg::String>("/mission/status", 10);

    auto period = std::chrono::duration<double>(1.0 / tick_rate);
    tick_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&Task2BtExecutor::tick, this));

    RCLCPP_INFO(get_logger(), "SAUVC Task 2 BT executor started at %.1f Hz", tick_rate);
  }

private:
  void initialise_blackboard(double operational_depth) {
    bb_->set("operational_depth", operational_depth);
    bb_->set("depth", 0.0);
    bb_->set("drum_visible", false);
    bb_->set("drum_color", std::string("unknown"));
    bb_->set("drum_offset_x", 0.0);
    bb_->set("drum_offset_y", 0.0);
    bb_->set("drum_range", 2.0);
    bb_->set("pinger_detected", false);
    bb_->set("pinger_bearing_deg", 0.0);
    bb_->set("drop_confirmed", false);
    bb_->set("target_mode", std::string("NONE"));
    bb_->set("target_score", 0.0);
    bb_->set("cmd_surge", 0.0);
    bb_->set("cmd_sway", 0.0);
    bb_->set("cmd_heave", 0.0);
    bb_->set("cmd_yaw", 0.0);
    bb_->set("drop_ball_cmd", false);
    bb_->set("mission_status", std::string("RUNNING"));
  }

  void tick() {
    if (mission_done_) {
      return;
    }

    const BT::NodeStatus status = tree_.tickOnce();
    publish_outputs();

    std_msgs::msg::String status_msg;
    std::string mission_status = "RUNNING";
    bb_->get("mission_status", mission_status);

    if (status == BT::NodeStatus::SUCCESS) {
      status_msg.data = mission_status;
      mission_done_ = true;
      RCLCPP_INFO(get_logger(), "Task 2 complete: %s", mission_status.c_str());
    } else if (status == BT::NodeStatus::FAILURE) {
      status_msg.data = mission_status;
      mission_done_ = true;
      RCLCPP_ERROR(get_logger(), "Task 2 failed: %s", mission_status.c_str());
    } else {
      status_msg.data = mission_status;
    }

    pub_status_->publish(status_msg);

    if (mission_done_) {
      zero_outputs();
      tick_timer_->cancel();
      shutdown_timer_ = create_wall_timer(2s, []() { rclcpp::shutdown(); });
    }
  }

  void publish_outputs() {
    geometry_msgs::msg::Twist cmd;
    double surge = 0.0;
    double sway = 0.0;
    double heave = 0.0;
    double yaw = 0.0;
    bool drop = false;
    bb_->get("cmd_surge", surge);
    bb_->get("cmd_sway", sway);
    bb_->get("cmd_heave", heave);
    bb_->get("cmd_yaw", yaw);
    bb_->get("drop_ball_cmd", drop);

    cmd.linear.x = surge;
    cmd.linear.y = sway;
    cmd.linear.z = heave;
    cmd.angular.z = yaw;
    pub_cmd_vel_->publish(cmd);

    std_msgs::msg::Bool drop_msg;
    drop_msg.data = drop;
    pub_drop_ball_->publish(drop_msg);
  }

  void zero_outputs() {
    pub_cmd_vel_->publish(geometry_msgs::msg::Twist());
    std_msgs::msg::Bool drop_msg;
    drop_msg.data = false;
    pub_drop_ball_->publish(drop_msg);
  }

  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  BT::Blackboard::Ptr bb_;
  std::unique_ptr<BT::StdCoutLogger> cout_logger_;

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_depth_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_drum_visible_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_drum_color_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_drum_offset_x_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_drum_offset_y_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_drum_range_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_pinger_detected_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_pinger_bearing_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_drop_confirmed_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_drop_ball_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;

  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr shutdown_timer_;
  bool mission_done_{false};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Task2BtExecutor>());
  rclcpp::shutdown();
  return 0;
}
