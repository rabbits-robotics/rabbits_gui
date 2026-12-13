// odometry_node: 車輪の実測の速度から、床の上の位置と向きをリアルタイムに出す。参考程度の精度。
//   入力: joint_states（sensor_msgs/JointState）。車輪 4 つの velocity を名前で引く
//   出力: /tf。odom → base_position（位置だけ）と base_position → base_footprint（ヨーだけ）。
//         joint_states を受けるたびに出す
//   パラメータ: wheel.wheel_d、wheel.body_d、wheel.sign、chassis.rot_sign（必須。偽ファームの定数と同じ値）、
//               wheel_joints（必須。FR, FL, BR, BL の順の関節名）、
//               wheel_velocity_offset（[rad/s] 車輪の velocity に足す補正。既定 0）、
//               odom_frame / position_frame / footprint_frame
// 計算は、bag の焼き込みと同じ OdometryIntegrator。最初の joint_states を受けた所が原点、向き 0。
// TF の時刻は joint_states の header.stamp のまま（ほかの TF と同じく、機体の時計）。0 なら受けた時刻。
// joint_states が届かない間（機体の電源断）は何も出さず、戻ってきたら、止まる前の位置から続ける
#ifndef RABBITS_GUI__NODE__ODOMETRY_NODE_HPP_
#define RABBITS_GUI__NODE__ODOMETRY_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "rabbits_gui/core/odometry_integrator.hpp"
#include "rabbits_gui/types/odometry_types.hpp"

namespace rabbits_gui
{

class OdometryNode : public rclcpp::Node
{
public:
  // 必須のパラメータが無いときは std::runtime_error、wheel_joints が 4 つでない、
  // wheel.wheel_d / wheel.body_d が 0 以下のときは std::invalid_argument
  explicit OdometryNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg);

  OdometryConfig config_;
  std::vector<std::string> wheel_joints_;
  std::string odom_frame_;
  std::string position_frame_;
  std::string footprint_frame_;
  std::unique_ptr<OdometryIntegrator> integrator_;  // 最初の joint_states で作る
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__NODE__ODOMETRY_NODE_HPP_
