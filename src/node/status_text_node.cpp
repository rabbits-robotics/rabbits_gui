#include "rabbits_gui/node/status_text_node.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "rabbits_gui/core/status_text.hpp"

namespace rabbits_gui
{

namespace
{
constexpr std::chrono::milliseconds PERIOD(100);  // 10 Hz

// モードの値（uint8）のパラメータ。0〜255 の外なら std::invalid_argument
uint8_t ModeValue(const std::string & name, int64_t value)
{
  if (value < 0 || value > 255) {
    throw std::invalid_argument(name + " must be 0 to 255");
  }
  return static_cast<uint8_t>(value);
}
}  // namespace

StatusTextNode::StatusTextNode(const rclcpp::NodeOptions & options)
: Node("status_text_node", options)
{
  const StatusRules defaults;
  rules_.chassis_mode = this->declare_parameter<std::string>("chassis_mode", defaults.chassis_mode);
  rules_.spin_value =
    ModeValue("spin_value", this->declare_parameter<int>("spin_value", defaults.spin_value));
  rules_.speed_mode = this->declare_parameter<std::string>("speed_mode", defaults.speed_mode);
  rules_.slow_value =
    ModeValue("slow_value", this->declare_parameter<int>("slow_value", defaults.slow_value));
  rules_.crouch_height = static_cast<float>(
    this->declare_parameter<double>("crouch_height", defaults.crouch_height));
  rules_.lean_roll =
    static_cast<float>(this->declare_parameter<double>("lean_roll", defaults.lean_roll));
  const double timeout = this->declare_parameter<double>("timeout", 1.0);
  if (!(timeout > 0.0)) {
    throw std::invalid_argument("timeout must be greater than 0");
  }
  timeout_ns_ = std::llround(timeout * 1e9);

  text_pub_ = this->create_publisher<std_msgs::msg::String>("status_text", 10);
  reference_sub_ = this->create_subscription<rabbits_msgs::msg::ReferenceCommand>(
    "reference_command", 10,
    std::bind(&StatusTextNode::ReferenceCB, this, std::placeholders::_1));
  robot_sub_ = this->create_subscription<rabbits_msgs::msg::GameDataRobot>(
    "game_data_robot", 10, std::bind(&StatusTextNode::RobotCB, this, std::placeholders::_1));
  timer_ = this->create_wall_timer(PERIOD, std::bind(&StatusTextNode::OnTimer, this));
}

void StatusTextNode::ReferenceCB(const rabbits_msgs::msg::ReferenceCommand::SharedPtr msg)
{
  reference_.mode_name = msg->mode_name;
  reference_.mode_value = msg->mode_value;
  reference_.body_height = msg->body_height;
  reference_.body_roll = msg->body_roll;
  has_reference_ = true;
  reference_ns_ = this->now().nanoseconds();
}

void StatusTextNode::RobotCB(const rabbits_msgs::msg::GameDataRobot::SharedPtr msg)
{
  robot_.hp = msg->current_hp;
  robot_.max_hp = msg->max_hp;
  robot_.heat = msg->current_heat;
  robot_.max_heat = msg->max_heat;
  has_robot_ = true;
  robot_ns_ = this->now().nanoseconds();
}

void StatusTextNode::OnTimer()
{
  const int64_t now = this->now().nanoseconds();
  reference_.valid = has_reference_ && IsFresh(reference_ns_, now, timeout_ns_);
  robot_.valid = has_robot_ && IsFresh(robot_ns_, now, timeout_ns_);
  std_msgs::msg::String out;
  out.data = StatusText(reference_, robot_, rules_);
  text_pub_->publish(out);
}

}  // namespace rabbits_gui

#ifndef RABBITS_GUI_EXCLUDE_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rabbits_gui::StatusTextNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
