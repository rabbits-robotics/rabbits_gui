// motor_plot_node: モータのフィードバックから、グラフ（rviz の Plotter2D）用の値をモータごとに出す。
//   入力: motor_joint_states（sensor_msgs/JointState）
//   出力: plot/<短い名前>/effort（std_msgs/Float32）。effort の絶対値。入力を受けるたびに出す
//   パラメータ: joints（関節名の並び）、short_names（短い名前の並び。同じ長さ）
// 届いたメッセージを写すだけで、内部状態を持たない。メッセージに無い関節の値は、その回は出さない
#ifndef RABBITS_GUI__NODE__MOTOR_PLOT_NODE_HPP_
#define RABBITS_GUI__NODE__MOTOR_PLOT_NODE_HPP_

#include <map>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>

#include "rabbits_gui/types/view_types.hpp"

namespace rabbits_gui
{

class MotorPlotNode : public rclcpp::Node
{
public:
  // joints と short_names の長さが違う、空、短い名前が重なるときは std::invalid_argument
  explicit MotorPlotNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg);

  std::vector<PlotJoint> joints_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr> effort_pubs_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__NODE__MOTOR_PLOT_NODE_HPP_
