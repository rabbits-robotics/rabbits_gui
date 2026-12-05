// imu_footprint_node: Actual（実機のフィードバック）の胴体の置き方 base_footprint → actual/base_link の TF を出す。
// 入力: imu/data（ファームの IMU 姿勢、REP-103）、joint_states（脚 4 本のモータ角）、TF actual/base_link → actual/imu_link
//   （robot_state_publisher が出す。首の角度を含む。取れなければ単位行列、WARN 1 回）
// 計算（joint_states を受けるたび）:
//   1. 脚のモータ角 → rabcl::LegLinkage::Forward → rabbits_description::ContactPointsOf で接地点 4 つ（解けない角は直前の姿勢を保つ）
//   2. 胴体の回転 R（footprint 基準の base、yaw なし）:
//        IMU: R_world_base = R_world_imu · R_base_imu⁻¹ を ZYX で分解し、yaw を 0 にして組み直す
//        LEGS: 4 輪が同じ平面に接地するとした PlaneFootprint の回転（ミキサーと同じ）
//      attitude_source = auto（imu/data が imu_timeout 以内なら IMU、無ければ LEGS）| imu | legs
//   3. 高さ h: height_mode = lowest_wheel（R で回した接地点の最も低いものが z = 0）| plane（PlaneFootprint の高さ）
//   4. TF: translation (0, 0, h)、rotation R、stamp は joint_states の stamp
// 寸法は linkage.* パラメータ（rabbits_description の config/gamma_linkage.yaml）
#ifndef RABBITS_GUI__NODE__IMU_FOOTPRINT_NODE_HPP_
#define RABBITS_GUI__NODE__IMU_FOOTPRINT_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <rabbits_description/linkage_params.hpp>
#include <rabcl/controller/leg_linkage.hpp>

class ImuFootprintNode : public rclcpp::Node
{
public:
  enum class Source { IMU, LEGS };

  explicit ImuFootprintNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // imu/data を受けたとき（now_s は受信時刻 [s]。テストから直接呼ぶ）。
  // orientation のノルムが 0.5 未満（未初期化）なら無視する
  void OnImu(const sensor_msgs::msg::Imu & msg, double now_s);
  // joint_states を受けたとき。base_to_imu = actual/base_link → actual/imu_link の回転（TF から。取れなければ単位）。
  // 戻り値は footprint_frame → base_frame の TF（stamp は msg の stamp）
  geometry_msgs::msg::TransformStamped Compute(
    const sensor_msgs::msg::JointState & msg, const tf2::Quaternion & base_to_imu, double now_s);
  // 直前の Compute が使った出どころ
  Source last_source() const {return last_source_;}

private:
  static constexpr size_t LEGS = 4;

  void ImuCB(const sensor_msgs::msg::Imu::SharedPtr msg);
  void JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg);
  tf2::Quaternion LookupBaseToImu();
  bool ImuUsable(double now_s) const;

  std::vector<std::string> leg_joints_;
  std::string attitude_source_;
  std::string height_mode_;
  double imu_timeout_ = 0.5;
  std::string footprint_frame_;
  std::string base_frame_;
  std::string imu_frame_;
  rabcl::LegLinkage linkage_;
  rabbits_description::FootprintParams footprint_;
  rabcl::LegPose pose_[LEGS];

  tf2::Quaternion imu_world_{0.0, 0.0, 0.0, 1.0};  // 最後に受けた有効な IMU 姿勢
  bool imu_valid_ = false;
  double last_imu_s_ = 0.0;
  Source last_source_ = Source::LEGS;
  bool source_logged_ = false;
  bool tf_warned_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
};

#endif  // RABBITS_GUI__NODE__IMU_FOOTPRINT_NODE_HPP_
