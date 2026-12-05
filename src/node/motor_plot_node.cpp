#include "rabbits_gui/node/motor_plot_node.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>

#include "rabbits_gui/core/motor_plot.hpp"

namespace rabbits_gui
{

MotorPlotNode::MotorPlotNode(const rclcpp::NodeOptions & options)
: Node("motor_plot_node", options)
{
  const std::vector<std::string> joints =
    this->declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>());
  const std::vector<std::string> short_names =
    this->declare_parameter<std::vector<std::string>>("short_names", std::vector<std::string>());
  if (joints.empty() || joints.size() != short_names.size()) {
    throw std::invalid_argument(
            "joints and short_names must be non-empty and have the same length");
  }
  const double peak_hold = this->declare_parameter<double>("peak_hold", 0.1);
  if (!(peak_hold >= 0.0)) {
    throw std::invalid_argument("peak_hold must be 0 or more");
  }
  const int64_t hold_ns = std::llround(peak_hold * 1e9);
  for (size_t i = 0; i < joints.size(); ++i) {
    if (effort_pubs_.count(short_names[i]) != 0) {
      throw std::invalid_argument("short_names has a duplicate: " + short_names[i]);
    }
    joints_.push_back({joints[i], short_names[i]});
    peaks_.emplace(short_names[i], PeakHold(hold_ns));
    effort_pubs_[short_names[i]] = this->create_publisher<std_msgs::msg::Float32>(
      "plot/" + short_names[i] + "/effort", 10);
    temperature_pubs_[short_names[i]] = this->create_publisher<std_msgs::msg::Float32>(
      "plot/" + short_names[i] + "/temperature", 10);
  }
  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "motor_joint_states", 10,
    std::bind(&MotorPlotNode::JointStateCB, this, std::placeholders::_1));
  status_sub_ = this->create_subscription<rabbits_msgs::msg::MotorStatus>(
    "motor_status", 10,
    std::bind(&MotorPlotNode::MotorStatusCB, this, std::placeholders::_1));
}

void MotorPlotNode::JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // 山を出し続ける長さは、画面を描く間隔に合わせるので、bag の時刻（sim time）ではなく実時間で数える
  const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  for (const PlotValue & value : EffortPlotValues(joints_, msg->name, msg->effort)) {
    std_msgs::msg::Float32 out;
    out.data = peaks_.at(value.short_name).Add(now_ns, value.value);
    effort_pubs_[value.short_name]->publish(out);
  }
}

void MotorPlotNode::MotorStatusCB(const rabbits_msgs::msg::MotorStatus::SharedPtr msg)
{
  for (const PlotValue & value : TemperaturePlotValues(joints_, msg->name, msg->temperature)) {
    std_msgs::msg::Float32 out;
    out.data = value.value;
    temperature_pubs_[value.short_name]->publish(out);
  }
}

}  // namespace rabbits_gui

#ifndef RABBITS_GUI_EXCLUDE_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rabbits_gui::MotorPlotNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
