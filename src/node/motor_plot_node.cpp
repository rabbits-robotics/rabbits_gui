#include "rabbits_gui/node/motor_plot_node.hpp"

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
  for (size_t i = 0; i < joints.size(); ++i) {
    if (effort_pubs_.count(short_names[i]) != 0) {
      throw std::invalid_argument("short_names has a duplicate: " + short_names[i]);
    }
    joints_.push_back({joints[i], short_names[i]});
    effort_pubs_[short_names[i]] = this->create_publisher<std_msgs::msg::Float32>(
      "plot/" + short_names[i] + "/effort", 10);
  }
  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "motor_joint_states", 10,
    std::bind(&MotorPlotNode::JointStateCB, this, std::placeholders::_1));
}

void MotorPlotNode::JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  for (const PlotValue & value : EffortPlotValues(joints_, msg->name, msg->effort)) {
    std_msgs::msg::Float32 out;
    out.data = value.value;
    effort_pubs_[value.short_name]->publish(out);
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
