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
#include <sensor_msgs/msg/joint_state.hpp>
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

const OdometryAddonConfig & Checked(const OdometryAddonConfig & config)
{
  if (config.integrate && config.wheel_joints.size() != 4) {
    throw std::invalid_argument("wheel_joints must have 4 names (FR, FL, BR, BL)");
  }
  return config;
}

}  // namespace

OdometryAddon::OdometryAddon(const OdometryAddonConfig & config)
: config_(Checked(config))
{
  if (config.integrate) {
    OdometryIntegrator check(config.odometry, 0);  // 定数の検査だけ（だめなら std::invalid_argument）
    static_cast<void>(check);
  }
}

std::vector<AddedTopic> OdometryAddon::Topics() const
{
  return {{config_.output_topic, "tf2_msgs/msg/TFMessage"}};
}

void OdometryAddon::Begin(const ScanResult & scan)
{
  begun_ = true;
  fixed_last_ns_ = scan.start_ns;
  if (config_.integrate) {
    integrator_ = std::make_unique<OdometryIntegrator>(config_.odometry, scan.start_ns);
  }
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
  if (!integrator_) {
    // 位置を積分しない設定: 原点に固定の TF を、決まった間隔で出す
    const int64_t period_ns = config_.odometry.hold_period_ns;
    while (period_ns > 0 && fixed_last_ns_ + period_ns <= t_ns) {
      fixed_last_ns_ += period_ns;
      Add({fixed_last_ns_, 0.0, 0.0, 0.0}, out);
    }
    return;
  }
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
  if (!begun_) {
    return;  // Begin の前
  }
  Hold(t_ns, out);
  if (!integrator_) {
    return;  // 位置を積分しない設定
  }

  if (topic == config_.joint_states_topic) {
    sensor_msgs::msg::JointState msg;
    if (!Deserialize(data, size, msg)) {
      return;
    }
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::array<double, 4> velocity = {nan, nan, nan, nan};  // そろわなければ NaN のまま = 位置を進めない
    for (size_t i = 0; i < msg.name.size(); ++i) {
      for (size_t k = 0; k < 4; ++k) {
        if (msg.name[i] == config_.wheel_joints[k] && i < msg.velocity.size()) {
          velocity[k] = msg.velocity[i];
        }
      }
    }
    Add(integrator_->OnWheels(t_ns, velocity), out);
  }
}

void OdometryAddon::End(int64_t end_ns, std::vector<AddedMessage> & out)
{
  if (begun_) {
    Hold(end_ns, out);
  }
}

}  // namespace rabbits_gui
