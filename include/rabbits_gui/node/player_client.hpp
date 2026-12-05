// PlayerClient: rosbag2 のプレーヤー（ros2 bag play）を、サービスで外から操作する。
//   - どの呼び出しも待たない（応答はコールバックで受ける）。rviz は GUI のスレッドでノードを回すので、待つと固まる
//   - プレーヤーが見えないとき（Available() が false）は、どの呼び出しも何もしない
//   - 一時停止中のシークは、成功したあと BURST_MESSAGES 個だけ送らせる（止めたままだと絵が変わらないため）
#ifndef RABBITS_GUI__NODE__PLAYER_CLIENT_HPP_
#define RABBITS_GUI__NODE__PLAYER_CLIENT_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_interfaces/srv/burst.hpp>
#include <rosbag2_interfaces/srv/get_rate.hpp>
#include <rosbag2_interfaces/srv/is_paused.hpp>
#include <rosbag2_interfaces/srv/pause.hpp>
#include <rosbag2_interfaces/srv/resume.hpp>
#include <rosbag2_interfaces/srv/seek.hpp>
#include <rosbag2_interfaces/srv/set_rate.hpp>

namespace rabbits_gui
{

class PlayerClient
{
public:
  static constexpr uint64_t BURST_MESSAGES = 60;  // 一時停止中のシークのあとに送る数（約 0.1 秒ぶん）

  explicit PlayerClient(
    rclcpp::Node::SharedPtr node, const std::string & player_node = "/rosbag2_player");

  // プレーヤーのサービス（7 つ全部）が見えているか
  bool Available() const;
  // 一時停止中なら、seek が成功したあと Burst(BURST_MESSAGES)
  void Seek(int64_t t_ns);
  // true → pause、false → resume
  void SetPaused(bool paused);
  void SetRate(double rate);
  // is_paused と get_rate を問い合わせる
  void Refresh();

  // 最後に応答で分かった状態。初期値は一時停止、1.0 倍
  bool paused() const {return state_->paused;}
  double rate() const {return state_->rate;}

private:
  struct State
  {
    bool paused = true;
    double rate = 1.0;
  };

  // 応答のコールバックは、このオブジェクトが消えたあとに来ることがある。状態は共有して持つ
  std::shared_ptr<State> state_;
  rclcpp::Client<rosbag2_interfaces::srv::Seek>::SharedPtr seek_;
  rclcpp::Client<rosbag2_interfaces::srv::Burst>::SharedPtr burst_;
  rclcpp::Client<rosbag2_interfaces::srv::Pause>::SharedPtr pause_;
  rclcpp::Client<rosbag2_interfaces::srv::Resume>::SharedPtr resume_;
  rclcpp::Client<rosbag2_interfaces::srv::SetRate>::SharedPtr set_rate_;
  rclcpp::Client<rosbag2_interfaces::srv::IsPaused>::SharedPtr is_paused_;
  rclcpp::Client<rosbag2_interfaces::srv::GetRate>::SharedPtr get_rate_;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__NODE__PLAYER_CLIENT_HPP_
