#include "rabbits_gui/node/imu_footprint_node.hpp"

#include <cmath>
#include <functional>
#include <stdexcept>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <rabbits_description/footprint.hpp>

namespace
{
constexpr const char * DEFAULT_LEG_JOINTS[] = {
  "right_front_leg_joint", "left_front_leg_joint", "right_back_leg_joint", "left_back_leg_joint"};
constexpr double MIN_QUATERNION_NORM = 0.5;  // これ未満は未初期化（0, 0, 0, 0）とみなす
}  // namespace

ImuFootprintNode::ImuFootprintNode(const rclcpp::NodeOptions & options)
: Node("imu_footprint_node", options),
  leg_joints_(this->declare_parameter<std::vector<std::string>>(
      "leg_joints", std::vector<std::string>(DEFAULT_LEG_JOINTS, DEFAULT_LEG_JOINTS + LEGS))),
  attitude_source_(this->declare_parameter<std::string>("attitude_source", "auto")),
  height_mode_(this->declare_parameter<std::string>("height_mode", "lowest_wheel")),
  imu_timeout_(this->declare_parameter<double>("imu_timeout", 0.5)),
  footprint_frame_(this->declare_parameter<std::string>("footprint_frame", "base_footprint")),
  base_frame_(this->declare_parameter<std::string>("base_frame", "actual/base_link")),
  imu_frame_(this->declare_parameter<std::string>("imu_frame", "actual/imu_link")),
  linkage_(rabbits_description::LoadLegLinkage(*this)),
  footprint_(rabbits_description::LoadFootprintParams(*this))
{
  if (leg_joints_.size() != LEGS) {
    throw std::invalid_argument("leg_joints must have 4 entries (FR, FL, BR, BL)");
  }
  if (attitude_source_ != "auto" && attitude_source_ != "imu" && attitude_source_ != "legs") {
    throw std::invalid_argument("attitude_source must be auto, imu or legs");
  }
  if (height_mode_ != "lowest_wheel" && height_mode_ != "plane") {
    throw std::invalid_argument("height_mode must be lowest_wheel or plane");
  }
  rabcl::LegPose zero = {};
  linkage_.Forward(0.0f, zero);
  for (size_t i = 0; i < LEGS; ++i) {
    pose_[i] = zero;
  }
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "imu/data", 10, std::bind(&ImuFootprintNode::ImuCB, this, std::placeholders::_1));
  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", 10,
    std::bind(&ImuFootprintNode::JointStateCB, this, std::placeholders::_1));
}

void ImuFootprintNode::ImuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  OnImu(*msg, this->now().seconds());
}

void ImuFootprintNode::JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  tf_broadcaster_->sendTransform(Compute(*msg, LookupBaseToImu(), this->now().seconds()));
}

tf2::Quaternion ImuFootprintNode::LookupBaseToImu()
{
  try {
    const geometry_msgs::msg::TransformStamped t =
      tf_buffer_->lookupTransform(base_frame_, imu_frame_, tf2::TimePointZero);
    tf2::Quaternion q;
    tf2::fromMsg(t.transform.rotation, q);
    return q;
  } catch (const tf2::TransformException & e) {
    if (!tf_warned_) {
      RCLCPP_WARN(
        this->get_logger(), "TF %s -> %s not available (%s); using identity",
        base_frame_.c_str(), imu_frame_.c_str(), e.what());
      tf_warned_ = true;
    }
    return tf2::Quaternion(0.0, 0.0, 0.0, 1.0);
  }
}

void ImuFootprintNode::OnImu(const sensor_msgs::msg::Imu & msg, double now_s)
{
  const auto & o = msg.orientation;
  const double norm = std::sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w);
  if (!(norm >= MIN_QUATERNION_NORM)) {
    return;  // 未初期化（0, 0, 0, 0）または NaN
  }
  imu_world_ = tf2::Quaternion(o.x / norm, o.y / norm, o.z / norm, o.w / norm);
  imu_valid_ = true;
  last_imu_s_ = now_s;
}

bool ImuFootprintNode::ImuUsable(double now_s) const
{
  if (attitude_source_ == "legs") {
    return false;
  }
  if (attitude_source_ == "imu") {
    return imu_valid_;
  }
  return imu_valid_ && now_s - last_imu_s_ <= imu_timeout_;
}

geometry_msgs::msg::TransformStamped ImuFootprintNode::Compute(
  const sensor_msgs::msg::JointState & msg, const tf2::Quaternion & base_to_imu, double now_s)
{
  // 1. 接地点
  for (size_t i = 0; i < LEGS; ++i) {
    for (size_t k = 0; k < msg.name.size() && k < msg.position.size(); ++k) {
      if (msg.name[k] == leg_joints_[i]) {
        rabcl::LegPose p;
        if (linkage_.Forward(static_cast<float>(msg.position[k]), p)) {
          pose_[i] = p;  // 解けない θ のときは直前の姿勢を保つ
        }
        break;
      }
    }
  }
  const rabbits_description::ContactPoints c =
    rabbits_description::ContactPointsOf(pose_, footprint_);
  double plane_q[4];
  double plane_h;
  rabbits_description::PlaneFootprint(c, plane_q, plane_h);

  // 2. 胴体の回転（yaw なし）
  const Source source = ImuUsable(now_s) ? Source::IMU : Source::LEGS;
  if (!source_logged_ || source != last_source_) {
    RCLCPP_INFO(
      this->get_logger(), "attitude from %s", source == Source::IMU ? "imu" : "legs");
    source_logged_ = true;
  }
  last_source_ = source;
  double q[4];
  if (source == Source::IMU) {
    const tf2::Quaternion world_base = imu_world_ * base_to_imu.inverse();
    double roll, pitch, yaw;
    tf2::Matrix3x3(world_base).getRPY(roll, pitch, yaw);
    tf2::Quaternion no_yaw;
    no_yaw.setRPY(roll, pitch, 0.0);
    q[0] = no_yaw.x();
    q[1] = no_yaw.y();
    q[2] = no_yaw.z();
    q[3] = no_yaw.w();
  } else {
    for (int k = 0; k < 4; ++k) {
      q[k] = plane_q[k];
    }
  }

  // 3. 高さ
  const double height = height_mode_ == "plane" ?
    plane_h : rabbits_description::LowestWheelHeight(c, q);

  // 4. TF
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = msg.header.stamp;
  t.header.frame_id = footprint_frame_;
  t.child_frame_id = base_frame_;
  t.transform.translation.x = 0.0;
  t.transform.translation.y = 0.0;
  t.transform.translation.z = height;
  t.transform.rotation.x = q[0];
  t.transform.rotation.y = q[1];
  t.transform.rotation.z = q[2];
  t.transform.rotation.w = q[3];
  return t;
}

#ifndef RABBITS_GUI_EXCLUDE_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuFootprintNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
