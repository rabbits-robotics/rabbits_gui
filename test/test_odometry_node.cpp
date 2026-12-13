#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <rabcl/controller/omni_drive.hpp>

#include "rabbits_gui/node/odometry_node.hpp"

namespace
{

using rabbits_gui::OdometryNode;
using sensor_msgs::msg::JointState;
using tf2_msgs::msg::TFMessage;

constexpr int64_t START = 1'796'000'000'000'000'000;
constexpr int64_t TICK = 10'000'000;
constexpr double WHEEL_D = 0.075;
constexpr double BODY_D = 0.328;

const std::vector<std::string> WHEEL_JOINTS = {
  "right_front_wheel_joint", "left_front_wheel_joint",
  "right_back_wheel_joint", "left_back_wheel_joint"};

rclcpp::NodeOptions Options(
  double wheel_d = WHEEL_D, const std::vector<std::string> & wheel_joints = WHEEL_JOINTS,
  double wheel_velocity_offset = 0.0)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter("wheel.wheel_d", wheel_d), rclcpp::Parameter("wheel.body_d", BODY_D),
      rclcpp::Parameter("wheel.sign", 1.0), rclcpp::Parameter("chassis.rot_sign", 1.0),
      rclcpp::Parameter("wheel_joints", wheel_joints),
      rclcpp::Parameter("wheel_velocity_offset", wheel_velocity_offset)});
  return options;
}

// 車体の速度（vx, vy, wz）で走っているときの joint_states。時刻は t_ns
JointState Joints(int64_t t_ns, double vx, double vy, double wz)
{
  rabcl::OmniDrive omni(WHEEL_D, BODY_D);
  double w[4];
  omni.CalcVel(vx, vy, wz, w[0], w[1], w[2], w[3]);
  JointState msg;
  msg.header.stamp = rclcpp::Time(t_ns);
  msg.name = {"yaw_joint", "pitch_joint", "right_front_wheel_joint", "left_front_wheel_joint",
    "right_back_wheel_joint", "left_back_wheel_joint"};
  msg.position = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  msg.velocity = {0.0, 0.0, w[0], w[1], w[2], w[3]};
  return msg;
}

// TF の 2 つ目の変換（base_position → base_footprint）のヨー
double YawOf(const TFMessage & msg)
{
  const auto & q = msg.transforms.at(1).transform.rotation;
  return 2.0 * std::atan2(q.z, q.w);
}

class OdometryNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override {Start(Options());}

  void Start(const rclcpp::NodeOptions & options)
  {
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    received_.clear();
    node_ = std::make_shared<OdometryNode>(options);
    helper_ = std::make_shared<rclcpp::Node>("odometry_node_test");
    sub_ = helper_->create_subscription<TFMessage>(
      "/tf", 100, [this](const TFMessage & msg) {received_.push_back(msg);});
    pub_ = helper_->create_publisher<JointState>("joint_states", 100);
    executor_->add_node(node_);
    executor_->add_node(helper_);
    ASSERT_TRUE(
      SpinUntil(
        [this]() {
          return pub_->get_subscription_count() == 1 && sub_->get_publisher_count() == 1;
        }));
  }

  // 条件が満たされるか、timeout が過ぎるまで回す。満たされたら true
  bool SpinUntil(
    const std::function<bool()> & done,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(3000))
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor_->spin_some(std::chrono::milliseconds(10));
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return done();
  }

  // 1 つ流して、TF が 1 つ出てくるのを待つ
  bool Send(const JointState & msg)
  {
    const size_t before = received_.size();
    pub_->publish(msg);
    return SpinUntil([this, before]() {return received_.size() == before + 1;});
  }

  // 車体の速度（vx, vy, wz）の joint_states を、10 ms 刻みの時刻で count 個流す。時刻は t_ns の次の刻みから
  bool Drive(int64_t t_ns, int count, double vx, double vy, double wz)
  {
    for (int i = 1; i <= count; ++i) {
      if (!Send(Joints(t_ns + i * TICK, vx, vy, wz))) {
        return false;
      }
    }
    return true;
  }

  std::shared_ptr<OdometryNode> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::Subscription<TFMessage>::SharedPtr sub_;
  rclcpp::Publisher<JointState>::SharedPtr pub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::vector<TFMessage> received_;
};

TEST_F(OdometryNodeTest, PublishesTwoTransformsWithTheStampOfJointStates)
{
  ASSERT_TRUE(Send(Joints(START, 0.0, 0.0, 0.0)));
  const TFMessage & tf = received_.back();
  ASSERT_EQ(tf.transforms.size(), 2u);
  EXPECT_EQ(tf.transforms[0].header.frame_id, "odom");
  EXPECT_EQ(tf.transforms[0].child_frame_id, "base_position");
  EXPECT_EQ(tf.transforms[1].header.frame_id, "base_position");
  EXPECT_EQ(tf.transforms[1].child_frame_id, "base_footprint");
  EXPECT_EQ(rclcpp::Time(tf.transforms[0].header.stamp).nanoseconds(), START);
  EXPECT_EQ(rclcpp::Time(tf.transforms[1].header.stamp).nanoseconds(), START);
  // 最初の joint_states を受けた所が原点、向き 0
  EXPECT_NEAR(tf.transforms[0].transform.translation.x, 0.0, 1e-9);
  EXPECT_NEAR(tf.transforms[0].transform.translation.y, 0.0, 1e-9);
  EXPECT_NEAR(YawOf(tf), 0.0, 1e-9);
}

TEST_F(OdometryNodeTest, MovesForwardWithTheWheels)
{
  ASSERT_TRUE(Send(Joints(START, 0.5, 0.0, 0.0)));
  ASSERT_TRUE(Drive(START, 100, 0.5, 0.0, 0.0));  // 0.5 m/s で 1 秒
  const TFMessage & tf = received_.back();
  EXPECT_NEAR(tf.transforms[0].transform.translation.x, 0.5, 0.01);
  EXPECT_NEAR(tf.transforms[0].transform.translation.y, 0.0, 1e-6);
  EXPECT_NEAR(YawOf(tf), 0.0, 1e-6);
  // 位置だけのフレームは回らず、向きのフレームは動かない
  EXPECT_NEAR(tf.transforms[0].transform.rotation.w, 1.0, 1e-9);
  EXPECT_NEAR(tf.transforms[1].transform.translation.x, 0.0, 1e-9);
}

TEST_F(OdometryNodeTest, TurnsWithTheWheels)
{
  ASSERT_TRUE(Send(Joints(START, 0.0, 0.0, 1.0)));
  ASSERT_TRUE(Drive(START, 50, 0.0, 0.0, 1.0));  // 1 rad/s で 0.5 秒
  const TFMessage & tf = received_.back();
  EXPECT_NEAR(YawOf(tf), 0.5, 0.01);
  EXPECT_NEAR(tf.transforms[0].transform.translation.x, 0.0, 1e-6);
  EXPECT_NEAR(tf.transforms[0].transform.translation.y, 0.0, 1e-6);
}

TEST_F(OdometryNodeTest, KeepsThePoseAcrossAPowerCut)
{
  ASSERT_TRUE(Send(Joints(START, 0.5, 0.0, 0.0)));
  ASSERT_TRUE(Drive(START, 100, 0.5, 0.0, 0.0));
  const double x = received_.back().transforms[0].transform.translation.x;
  // 5 秒あいて戻る。あいていた間は積分しない
  ASSERT_TRUE(Send(Joints(START + 6'000'000'000, 0.5, 0.0, 0.0)));
  EXPECT_NEAR(received_.back().transforms[0].transform.translation.x, x, 1e-9);
  ASSERT_TRUE(Send(Joints(START + 6'000'000'000 + TICK, 0.5, 0.0, 0.0)));
  EXPECT_NEAR(received_.back().transforms[0].transform.translation.x, x + 0.5 * 0.01, 1e-6);
}

TEST_F(OdometryNodeTest, DoesNotMoveWhenAWheelIsMissing)
{
  ASSERT_TRUE(Send(Joints(START, 0.5, 0.0, 0.0)));
  for (int i = 1; i <= 10; ++i) {
    JointState msg = Joints(START + i * TICK, 0.5, 0.0, 0.0);
    msg.name.pop_back();  // 左後の車輪が無い
    msg.position.pop_back();
    msg.velocity.pop_back();
    ASSERT_TRUE(Send(msg));
  }
  EXPECT_NEAR(received_.back().transforms[0].transform.translation.x, 0.0, 1e-9);
}

// 止まっている車輪のフィードバックが、量子化の切り捨てで 4 輪とも小さな負の値になっているとき
JointState StillButQuantized(int64_t t_ns, double reading)
{
  JointState msg = Joints(t_ns, 0.0, 0.0, 0.0);
  for (size_t i = 2; i < msg.velocity.size(); ++i) {
    msg.velocity[i] = reading;
  }
  return msg;
}

TEST_F(OdometryNodeTest, QuantizedZeroTurnsTheHeadingWithoutTheOffset)
{
  for (int i = 0; i <= 100; ++i) {
    ASSERT_TRUE(Send(StillButQuantized(START + i * TICK, -0.04884)));
  }
  EXPECT_GT(std::abs(YawOf(received_.back())), 0.005);  // 1 秒で約 0.011 rad 回ってしまう
}

TEST_F(OdometryNodeTest, WheelVelocityOffsetCancelsTheQuantizedZero)
{
  Start(Options(WHEEL_D, WHEEL_JOINTS, 0.04884));
  for (int i = 0; i <= 100; ++i) {
    ASSERT_TRUE(Send(StillButQuantized(START + i * TICK, -0.04884)));
  }
  const TFMessage & tf = received_.back();
  EXPECT_NEAR(YawOf(tf), 0.0, 1e-9);
  EXPECT_NEAR(tf.transforms[0].transform.translation.x, 0.0, 1e-9);
  EXPECT_NEAR(tf.transforms[0].transform.translation.y, 0.0, 1e-9);
}

TEST(OdometryNodeParams, MissingConstantsThrow)
{
  rclcpp::init(0, nullptr);
  EXPECT_THROW(std::make_shared<OdometryNode>(), std::runtime_error);
  rclcpp::shutdown();
}

TEST(OdometryNodeParams, InvalidValuesThrow)
{
  rclcpp::init(0, nullptr);
  EXPECT_THROW(std::make_shared<OdometryNode>(Options(0.0)), std::invalid_argument);
  EXPECT_THROW(
    std::make_shared<OdometryNode>(Options(WHEEL_D, {"a", "b", "c"})), std::invalid_argument);
  rclcpp::shutdown();
}

}  // namespace
