#include "rabbits_gui/node/odometry_addon.hpp"

#include <array>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <stdexcept>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_msgs/msg/tf_message.hpp>

namespace rabbits_gui
{

namespace
{

// CDR のバイト列をメッセージにする。復号できなければ false
template<typename T>
bool Deserialize(const uint8_t * data, size_t size, T & msg)
{
  if (data == nullptr || size == 0) {
    return false;
  }
  try {
    rclcpp::SerializedMessage serialized(size);
    rcl_serialized_message_t & raw = serialized.get_rcl_serialized_message();
    std::memcpy(raw.buffer, data, size);
    raw.buffer_length = size;
    rclcpp::Serialization<T> serialization;
    serialization.deserialize_message(&serialized, &msg);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

// 四元数からヨーを出す。四元数が無効（ノルムが 0.5〜1.5 の外、NaN）なら false
bool YawOf(const sensor_msgs::msg::Imu & msg, double & yaw)
{
  const double x = msg.orientation.x;
  const double y = msg.orientation.y;
  const double z = msg.orientation.z;
  const double w = msg.orientation.w;
  const double norm2 = x * x + y * y + z * z + w * w;
  if (!std::isfinite(norm2) || norm2 < 0.25 || norm2 > 2.25) {
    return false;
  }
  double roll = 0.0;
  double pitch = 0.0;
  tf2::Matrix3x3(tf2::Quaternion(x, y, z, w).normalized()).getRPY(roll, pitch, yaw);
  return std::isfinite(yaw);
}

const OdometryAddonConfig & Checked(const OdometryAddonConfig & config)
{
  if (config.wheel_joints.size() != 4) {
    throw std::invalid_argument("wheel_joints must have 4 names (FR, FL, BR, BL)");
  }
  return config;
}

}  // namespace

OdometryAddon::OdometryAddon(const OdometryAddonConfig & config)
: config_(Checked(config))
{
  OdometryIntegrator check(config.odometry, 0);  // 定数の検査だけ（だめなら std::invalid_argument）
  static_cast<void>(check);
}

std::vector<AddedTopic> OdometryAddon::Topics() const
{
  return {{config_.output_topic, "tf2_msgs/msg/TFMessage"}};
}

void OdometryAddon::Begin(const ScanResult & scan)
{
  integrator_ = std::make_unique<OdometryIntegrator>(config_.odometry, scan.start_ns);
}

void OdometryAddon::Add(const OdometryPose & pose, std::vector<AddedMessage> & out) const
{
  const rclcpp::Time stamp(pose.t_ns);
  tf2_msgs::msg::TFMessage msg;
  msg.transforms.resize(2);
  geometry_msgs::msg::TransformStamped & position = msg.transforms[0];
  position.header.stamp = stamp;
  position.header.frame_id = config_.odom_frame;
  position.child_frame_id = config_.position_frame;
  position.transform.translation.x = pose.x;
  position.transform.translation.y = pose.y;
  position.transform.rotation.w = 1.0;
  geometry_msgs::msg::TransformStamped & heading = msg.transforms[1];
  heading.header.stamp = stamp;
  heading.header.frame_id = config_.position_frame;
  heading.child_frame_id = config_.footprint_frame;
  heading.transform.rotation.z = std::sin(pose.yaw / 2.0);
  heading.transform.rotation.w = std::cos(pose.yaw / 2.0);

  rclcpp::Serialization<tf2_msgs::msg::TFMessage> serialization;
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&msg, &serialized);
  const rcl_serialized_message_t & raw = serialized.get_rcl_serialized_message();
  out.push_back(
    {config_.output_topic, pose.t_ns,
      std::vector<uint8_t>(raw.buffer, raw.buffer + raw.buffer_length)});
}

void OdometryAddon::Hold(int64_t t_ns, std::vector<AddedMessage> & out)
{
  held_.clear();
  integrator_->HoldTo(t_ns, held_);
  for (const OdometryPose & pose : held_) {
    Add(pose, out);
  }
}

void OdometryAddon::OnMessage(
  const std::string & topic, int64_t t_ns, const uint8_t * data, size_t size,
  std::vector<AddedMessage> & out)
{
  if (!integrator_) {
    return;  // Begin の前
  }
  Hold(t_ns, out);

  if (topic == config_.joint_states_topic) {
    sensor_msgs::msg::JointState msg;
    if (!Deserialize(data, size, msg)) {
      return;
    }
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::array<double, 4> velocity = {nan, nan, nan, nan};  // そろわなければ NaN のまま = 位置を進めない
    for (size_t i = 0; i < msg.name.size(); ++i) {
      if (msg.name[i] == config_.yaw_joint) {
        if (i < msg.position.size()) {
          integrator_->OnNeckYaw(t_ns, msg.position[i]);
        }
        continue;
      }
      for (size_t k = 0; k < 4; ++k) {
        if (msg.name[i] == config_.wheel_joints[k] && i < msg.velocity.size()) {
          velocity[k] = msg.velocity[i];
        }
      }
    }
    Add(integrator_->OnWheels(t_ns, velocity), out);
  } else if (topic == config_.imu_topic) {
    sensor_msgs::msg::Imu msg;
    double yaw = 0.0;
    if (Deserialize(data, size, msg) && YawOf(msg, yaw)) {
      integrator_->OnImuYaw(t_ns, yaw);
    }
  }
}

void OdometryAddon::End(int64_t end_ns, std::vector<AddedMessage> & out)
{
  if (integrator_) {
    Hold(end_ns, out);
  }
}

}  // namespace rabbits_gui
