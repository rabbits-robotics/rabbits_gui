// motor_plot_node: モータのフィードバックから、グラフ（rviz の Plotter2D）用の値をモータごとに出す。
//   入力: motor_joint_states（sensor_msgs/JointState）、motor_status（rabbits_msgs/MotorStatus）
//   出力: plot/<短い名前>/effort（std_msgs/Float32）。effort の絶対値の、直近 peak_hold 秒の最大値。
//         入力を受けるたびに出す
//         plot/<短い名前>/temperature（std_msgs/Float32）。温度 [℃]。受けた値をそのまま、受けるたびに出す
//   パラメータ: joints（関節名の並び）、short_names（短い名前の並び。同じ長さ）、
//               peak_hold（[s] 山を出し続ける長さ。0 なら絶対値をそのまま出す）
// メッセージに無い関節の値は、その回は出さない。
// peak_hold は実時間で数える。Plotter2D は画面を 1 回描くごとに最新の値を 1 つしか取り込まないので、
// 描く間隔より長く山を出し続けて、短い山（復電の直後の電流など）を取りこぼさせない
#ifndef RABBITS_GUI__NODE__MOTOR_PLOT_NODE_HPP_
#define RABBITS_GUI__NODE__MOTOR_PLOT_NODE_HPP_

#include <map>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>

#include <rabbits_msgs/msg/motor_status.hpp>

#include "rabbits_gui/core/peak_hold.hpp"
#include "rabbits_gui/types/view_types.hpp"

namespace rabbits_gui
{

class MotorPlotNode : public rclcpp::Node
{
public:
  // joints と short_names の長さが違う、空、短い名前が重なる、peak_hold が負のときは
  // std::invalid_argument
  explicit MotorPlotNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg);
  void MotorStatusCB(const rabbits_msgs::msg::MotorStatus::SharedPtr msg);

  std::vector<PlotJoint> joints_;
  std::map<std::string, PeakHold> peaks_;  // 短い名前ごと
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr> effort_pubs_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr> temperature_pubs_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<rabbits_msgs::msg::MotorStatus>::SharedPtr status_sub_;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__NODE__MOTOR_PLOT_NODE_HPP_
