// オドメトリ（床の上の位置と向き）を、メッセージとやり取りする部品。
// bag の焼き込み（OdometryAddon）とリアルタイムのノード（OdometryNode）が、同じものを使う。
//   WheelVelocities: joint_states から、車輪 4 つの velocity を名前で引く
//   OdometryTf: 位置を、odom → base_position（位置だけ）と base_position → base_footprint（ヨーだけ）の
//               2 つの TF にする。位置だけのフレームを挟むのは、rviz の視点が「位置だけ」を追えるようにするため
//               （機体が回っても画面は回らない）
#ifndef RABBITS_GUI__NODE__ODOMETRY_TF_HPP_
#define RABBITS_GUI__NODE__ODOMETRY_TF_HPP_

#include <array>
#include <string>
#include <vector>

#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "rabbits_gui/types/odometry_types.hpp"

namespace rabbits_gui
{

// wheel_joints（FR, FL, BR, BL の順の関節名。4 つ）の velocity [rad/s]。
// メッセージに無い車輪、velocity が足りない車輪は NaN にする（OdometryIntegrator は、NaN があれば位置を進めない）
std::array<double, 4> WheelVelocities(
  const sensor_msgs::msg::JointState & msg, const std::vector<std::string> & wheel_joints);

// 位置を 2 つの TF にする。時刻は pose.t_ns
tf2_msgs::msg::TFMessage OdometryTf(
  const OdometryPose & pose, const std::string & odom_frame, const std::string & position_frame,
  const std::string & footprint_frame);

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__NODE__ODOMETRY_TF_HPP_
