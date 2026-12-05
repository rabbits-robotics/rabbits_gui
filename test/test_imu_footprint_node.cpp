#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <rabbits_description/footprint.hpp>
#include <rabcl/controller/leg_linkage.hpp>

#include "rabbits_gui/node/imu_footprint_node.hpp"

namespace
{

// gamma の寸法（rabbits_description config/gamma_linkage.yaml と同じ。YAML は読まない）
std::vector<rclcpp::Parameter> GammaOverrides()
{
  return {
    rclcpp::Parameter("linkage.crank_length", 0.041),
    rclcpp::Parameter("linkage.crank_angle_zero", 1.0471976),
    rclcpp::Parameter("linkage.coupler_length", 0.03975),
    rclcpp::Parameter("linkage.bar_length", 0.060),
    rclcpp::Parameter("linkage.bar_pivot", std::vector<double>{-0.026, -0.049}),
    rclcpp::Parameter("linkage.coupler_pin", std::vector<double>{0.0, 0.0175}),
    rclcpp::Parameter("linkage.wheel", std::vector<double>{0.0383, -0.044}),
    rclcpp::Parameter("linkage.theta_max", 1.5707963),
    rclcpp::Parameter("linkage.leg_radius", 0.092),
    rclcpp::Parameter("linkage.leg_axis_z", 0.0315),
    rclcpp::Parameter("linkage.wheel_radius", 0.0375),
    rclcpp::Parameter(
      "linkage.leg_azimuth", std::vector<double>{-0.7854, 0.7854, -2.3562, 2.3562}),
  };
}

constexpr rabcl::LegLinkageConfig LINKAGE = {
  0.041f, 1.0471976f, 0.03975f, 0.060f, -0.026f, -0.049f, 0.0f, 0.0175f, 0.0383f, -0.044f,
  1.5707963f};

sensor_msgs::msg::JointState Legs(float fr, float fl, float br, float bl)
{
  sensor_msgs::msg::JointState m;
  m.header.stamp.sec = 5;
  m.name = {"right_front_leg_joint", "left_front_leg_joint", "right_back_leg_joint",
    "left_back_leg_joint"};
  m.position = {fr, fl, br, bl};
  return m;
}

sensor_msgs::msg::Imu ImuRpy(double r, double p, double y)
{
  sensor_msgs::msg::Imu m;
  tf2::Quaternion q;
  q.setRPY(r, p, y);
  m.orientation = tf2::toMsg(q);
  return m;
}

void Rpy(const geometry_msgs::msg::TransformStamped & t, double & r, double & p, double & y)
{
  tf2::Quaternion q;
  tf2::fromMsg(t.transform.rotation, q);
  tf2::Matrix3x3(q).getRPY(r, p, y);
}

const tf2::Quaternion IDENTITY(0, 0, 0, 1);

}  // namespace

class ImuFootprintNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    node_ = std::make_shared<ImuFootprintNode>(
      rclcpp::NodeOptions().parameter_overrides(GammaOverrides()));
  }

  void TearDown() override
  {
    node_.reset();
  }

  std::shared_ptr<ImuFootprintNode> node_;
};

TEST_F(ImuFootprintNodeTest, ImuRollBecomesBodyRollWithoutYaw)
{
  node_->OnImu(ImuRpy(0.1, 0.0, 1.0), 0.0);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.01);
  double r, p, y;
  Rpy(t, r, p, y);
  EXPECT_NEAR(r, 0.1, 1e-6);
  EXPECT_NEAR(p, 0.0, 1e-6);
  EXPECT_NEAR(y, 0.0, 1e-9);
  EXPECT_EQ(t.header.frame_id, "base_footprint");
  EXPECT_EQ(t.child_frame_id, "actual/base_link");
  EXPECT_EQ(t.header.stamp.sec, 5);
  EXPECT_DOUBLE_EQ(t.transform.translation.x, 0.0);
  EXPECT_DOUBLE_EQ(t.transform.translation.y, 0.0);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::IMU);
}

TEST_F(ImuFootprintNodeTest, NeckYaw90TurnsImuPitchIntoBodyRoll)
{
  tf2::Quaternion neck;
  neck.setRPY(0.0, 0.0, M_PI / 2);  // base → imu が z 軸 90°
  tf2::Quaternion tilt;
  tilt.setRPY(0.0, 0.1, 0.0);  // IMU 座標でピッチ 0.1
  sensor_msgs::msg::Imu m;
  m.orientation = tf2::toMsg(neck * tilt);  // R_world_imu = R_world_base(= 単位) · R_base_imu · 傾き
  node_->OnImu(m, 0.0);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), neck, 0.01);
  double r, p, y;
  Rpy(t, r, p, y);
  // R_world_base = R_world_imu · R_base_imu⁻¹ = neck · tilt · neck⁻¹ = 回した y 軸（= −x）回りの 0.1
  EXPECT_NEAR(r, -0.1, 1e-6);
  EXPECT_NEAR(p, 0.0, 1e-6);
  EXPECT_NEAR(y, 0.0, 1e-9);
}

TEST_F(ImuFootprintNodeTest, LowestWheelTouchesGroundWhenTilted)
{
  node_->OnImu(ImuRpy(0.1, -0.05, 0.0), 0.0);
  const auto t = node_->Compute(Legs(0.3f, 0.9f, 0.6f, 0.6f), IDENTITY, 0.01);
  // Compute と同じ接地点を description の関数で作り直し、TF で回して最小 z が 0 になることを確認
  rabcl::LegLinkage link(LINKAGE);
  rabcl::LegPose pose[4];
  const float theta[4] = {0.3f, 0.9f, 0.6f, 0.6f};
  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(link.Forward(theta[i], pose[i]));
  }
  const rabbits_description::FootprintParams params = {
    0.092f, 0.0375f, {-0.7854, 0.7854, -2.3562, 2.3562}, 0.0315f};
  const auto c = rabbits_description::ContactPointsOf(pose, params);
  tf2::Quaternion q;
  tf2::fromMsg(t.transform.rotation, q);
  const tf2::Matrix3x3 R(q);
  double min_z = 1e9;
  double max_z = -1e9;
  for (int i = 0; i < 4; ++i) {
    const tf2::Vector3 v = R * tf2::Vector3(c.p[i][0], c.p[i][1], c.p[i][2]);
    const double z = v.z() + t.transform.translation.z;
    min_z = std::min(min_z, z);
    max_z = std::max(max_z, z);
  }
  EXPECT_NEAR(min_z, 0.0, 1e-6);
  EXPECT_GT(max_z, 1e-3);
}

TEST_F(ImuFootprintNodeTest, FallsBackToLegsWhenImuTimesOut)
{
  node_->OnImu(ImuRpy(0.1, 0.0, 0.0), 0.0);
  node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.4);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::IMU);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.6);  // 0.5 s 超
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::LEGS);
  double r, p, y;
  Rpy(t, r, p, y);
  EXPECT_NEAR(r, 0.0, 1e-9);  // 脚が揃っているので水平
  node_->OnImu(ImuRpy(0.1, 0.0, 0.0), 0.7);
  node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.71);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::IMU);
}

TEST_F(ImuFootprintNodeTest, LegsModeMatchesPlaneFootprint)
{
  auto overrides = GammaOverrides();
  overrides.emplace_back("attitude_source", "legs");
  overrides.emplace_back("height_mode", "plane");
  auto legs_node = std::make_shared<ImuFootprintNode>(
    rclcpp::NodeOptions().parameter_overrides(overrides));
  legs_node->OnImu(ImuRpy(0.3, 0.0, 0.0), 0.0);  // IMU が来ていても使わない
  const auto t = legs_node->Compute(Legs(0.3f, 0.3f, 0.9f, 0.9f), IDENTITY, 0.01);
  EXPECT_EQ(legs_node->last_source(), ImuFootprintNode::Source::LEGS);
  // ミキサーと同じ PlaneFootprint の値
  rabcl::LegLinkage link(LINKAGE);
  rabcl::LegPose pose[4];
  const float theta[4] = {0.3f, 0.3f, 0.9f, 0.9f};
  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(link.Forward(theta[i], pose[i]));
  }
  const rabbits_description::FootprintParams params = {
    0.092f, 0.0375f, {-0.7854, 0.7854, -2.3562, 2.3562}, 0.0315f};
  const auto c = rabbits_description::ContactPointsOf(pose, params);
  double q[4];
  double h;
  rabbits_description::PlaneFootprint(c, q, h);
  EXPECT_NEAR(t.transform.translation.z, h, 1e-9);
  EXPECT_NEAR(t.transform.rotation.x, q[0], 1e-9);
  EXPECT_NEAR(t.transform.rotation.y, q[1], 1e-9);
  EXPECT_NEAR(t.transform.rotation.w, q[3], 1e-9);
  double r, p, y;
  Rpy(t, r, p, y);
  EXPECT_GT(p, 0.01);  // 前脚が浅い = 前下がり
}

TEST_F(ImuFootprintNodeTest, ZeroQuaternionFallsBackToLegs)
{
  sensor_msgs::msg::Imu m;
  m.orientation.w = 0.0;  // 既定は単位（w = 1）なので、未初期化の (0, 0, 0, 0) を明示する
  node_->OnImu(m, 0.0);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.01);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::LEGS);
  EXPECT_FALSE(std::isnan(t.transform.rotation.w));
  EXPECT_FALSE(std::isnan(t.transform.translation.z));
  EXPECT_GT(t.transform.translation.z, 0.05);
}

TEST_F(ImuFootprintNodeTest, KeepsLastLegPoseWhenLegsAbsent)
{
  const auto t1 = node_->Compute(Legs(0.3f, 0.3f, 0.9f, 0.9f), IDENTITY, 0.0);
  sensor_msgs::msg::JointState wheels_only;
  wheels_only.name = {"right_front_wheel_joint"};
  wheels_only.position = {1.0};
  const auto t2 = node_->Compute(wheels_only, IDENTITY, 0.01);
  EXPECT_DOUBLE_EQ(t2.transform.translation.z, t1.transform.translation.z);
  EXPECT_DOUBLE_EQ(t2.transform.rotation.x, t1.transform.rotation.x);
  EXPECT_DOUBLE_EQ(t2.transform.rotation.y, t1.transform.rotation.y);
}

TEST_F(ImuFootprintNodeTest, KeepsLastLegPoseWhenAngleIsUnsolvable)
{
  const auto t1 = node_->Compute(Legs(0.3f, 0.3f, 0.9f, 0.9f), IDENTITY, 0.0);
  const auto t2 = node_->Compute(Legs(3.3f, 3.3f, 3.3f, 3.3f), IDENTITY, 0.01);  // 解けない θ
  EXPECT_DOUBLE_EQ(t2.transform.translation.z, t1.transform.translation.z);
  EXPECT_DOUBLE_EQ(t2.transform.rotation.x, t1.transform.rotation.x);
}

TEST_F(ImuFootprintNodeTest, NanQuaternionFallsBackToLegs)
{
  sensor_msgs::msg::Imu m;
  m.orientation.w = std::nan("");
  node_->OnImu(m, 0.0);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.01);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::LEGS);
  EXPECT_FALSE(std::isnan(t.transform.rotation.w));
  EXPECT_FALSE(std::isnan(t.transform.translation.z));
}
