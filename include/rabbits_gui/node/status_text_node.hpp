// status_text_node: 画面の隅に出すテキスト（モード、HP、熱量）を出す。
//   入力: reference_command（rabbits_msgs/ReferenceCommand）、game_data_robot（rabbits_msgs/GameDataRobot）
//   出力: status_text（std_msgs/String）。2 行。10 Hz
//   パラメータ: chassis_mode / spin_value / speed_mode / slow_value / crouch_height / lean_roll（モードの判定の決まり）、
//               timeout（[s] これ以上届かなければ -- にする）
//               spin_value / slow_value が 0〜255 の外、timeout が 0 以下のときは std::invalid_argument
// 最後に受けた値を写すだけ。新しさはノードの時計（bag の再生では sim time）で判定し、時刻が戻ったら古いとみなす。
// 出す周期は壁時計（再生を一時停止していても出し続け、止めた時点の値を保つ）
#ifndef RABBITS_GUI__NODE__STATUS_TEXT_NODE_HPP_
#define RABBITS_GUI__NODE__STATUS_TEXT_NODE_HPP_

#include <cstdint>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <rabbits_msgs/msg/game_data_robot.hpp>
#include <rabbits_msgs/msg/reference_command.hpp>

#include "rabbits_gui/types/view_types.hpp"

namespace rabbits_gui
{

class StatusTextNode : public rclcpp::Node
{
public:
  explicit StatusTextNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void ReferenceCB(const rabbits_msgs::msg::ReferenceCommand::SharedPtr msg);
  void RobotCB(const rabbits_msgs::msg::GameDataRobot::SharedPtr msg);
  void OnTimer();

  StatusRules rules_;
  int64_t timeout_ns_ = 0;
  ReferenceView reference_;
  RobotView robot_;
  bool has_reference_ = false;
  bool has_robot_ = false;
  int64_t reference_ns_ = 0;  // 最後に受けた時刻（ノードの時計）
  int64_t robot_ns_ = 0;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr text_pub_;
  rclcpp::Subscription<rabbits_msgs::msg::ReferenceCommand>::SharedPtr reference_sub_;
  rclcpp::Subscription<rabbits_msgs::msg::GameDataRobot>::SharedPtr robot_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__NODE__STATUS_TEXT_NODE_HPP_
