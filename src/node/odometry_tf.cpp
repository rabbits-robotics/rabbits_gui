#include "rabbits_gui/node/odometry_tf.hpp"

#include <cmath>
#include <limits>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/time.hpp>

namespace rabbits_gui
{

std::array<double, 4> WheelVelocities(
  const sensor_msgs::msg::JointState & msg, const std::vector<std::string> & wheel_joints)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::array<double, 4> velocity = {nan, nan, nan, nan};  // そろわなければ NaN のまま = 位置を進めない
  for (size_t i = 0; i < msg.name.size(); ++i) {
    for (size_t k = 0; k < 4 && k < wheel_joints.size(); ++k) {
      if (msg.name[i] == wheel_joints[k] && i < msg.velocity.size()) {
        velocity[k] = msg.velocity[i];
      }
    }
  }
  return velocity;
}

tf2_msgs::msg::TFMessage OdometryTf(
  const OdometryPose & pose, const std::string & odom_frame, const std::string & position_frame,
  const std::string & footprint_frame)
{
  const rclcpp::Time stamp(pose.t_ns);
  tf2_msgs::msg::TFMessage msg;
  msg.transforms.resize(2);
  geometry_msgs::msg::TransformStamped & position = msg.transforms[0];
  position.header.stamp = stamp;
  position.header.frame_id = odom_frame;
  position.child_frame_id = position_frame;
  position.transform.translation.x = pose.x;
  position.transform.translation.y = pose.y;
  position.transform.rotation.w = 1.0;
  geometry_msgs::msg::TransformStamped & heading = msg.transforms[1];
  heading.header.stamp = stamp;
  heading.header.frame_id = position_frame;
  heading.child_frame_id = footprint_frame;
  heading.transform.rotation.z = std::sin(pose.yaw / 2.0);
  heading.transform.rotation.w = std::cos(pose.yaw / 2.0);
  return msg;
}

}  // namespace rabbits_gui
