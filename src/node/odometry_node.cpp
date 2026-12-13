#include "rabbits_gui/node/odometry_node.hpp"

#include <exception>
#include <functional>
#include <stdexcept>

#include <rclcpp/time.hpp>

#include "rabbits_gui/node/odometry_tf.hpp"

namespace rabbits_gui
{

namespace
{

// 必須のパラメータ。足りない、型が違うときは std::runtime_error（パラメータ名を入れる）
template<typename T>
T Require(rclcpp::Node & node, const std::string & name)
{
  try {
    return node.declare_parameter<T>(name);
  } catch (const std::exception & e) {
    throw std::runtime_error("parameter '" + name + "' is required (" + e.what() + ")");
  }
}

}  // namespace

OdometryNode::OdometryNode(const rclcpp::NodeOptions & options)
: Node("odometry_node", options)
{
  config_.wheel_d = Require<double>(*this, "wheel.wheel_d");
  config_.body_d = Require<double>(*this, "wheel.body_d");
  config_.wheel_sign = Require<double>(*this, "wheel.sign");
  config_.rot_sign = Require<double>(*this, "chassis.rot_sign");
  wheel_joints_ = Require<std::vector<std::string>>(*this, "wheel_joints");
  if (wheel_joints_.size() != 4) {
    throw std::invalid_argument("wheel_joints must have 4 names (FR, FL, BR, BL)");
  }
  config_.wheel_velocity_offset = this->declare_parameter<double>("wheel_velocity_offset", 0.0);
  OdometryIntegrator check(config_, 0);  // 定数の検査だけ（だめなら std::invalid_argument）
  static_cast<void>(check);
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
  position_frame_ = this->declare_parameter<std::string>("position_frame", "base_position");
  footprint_frame_ = this->declare_parameter<std::string>("footprint_frame", "base_footprint");

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", 10,
    std::bind(&OdometryNode::JointStateCB, this, std::placeholders::_1));
}

void OdometryNode::JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  int64_t t_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
  if (t_ns == 0) {
    t_ns = this->now().nanoseconds();
  }
  if (!integrator_) {
    integrator_ = std::make_unique<OdometryIntegrator>(config_, t_ns);
  }
  const OdometryPose pose = integrator_->OnWheels(t_ns, WheelVelocities(*msg, wheel_joints_));
  tf_broadcaster_->sendTransform(
    OdometryTf(pose, odom_frame_, position_frame_, footprint_frame_).transforms);
}

}  // namespace rabbits_gui

#ifndef RABBITS_GUI_EXCLUDE_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rabbits_gui::OdometryNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
