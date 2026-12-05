#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>

#include <rabbits_msgs/msg/motor_status.hpp>

#include "rabbits_gui/node/motor_plot_node.hpp"

namespace
{

using rabbits_gui::MotorPlotNode;

// peak_hold を渡さなければ、ノードの既定値のまま
rclcpp::NodeOptions Options(
  const std::vector<std::string> & joints, const std::vector<std::string> & short_names)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter("joints", joints), rclcpp::Parameter("short_names", short_names)});
  return options;
}

rclcpp::NodeOptions Options(
  const std::vector<std::string> & joints, const std::vector<std::string> & short_names,
  double peak_hold)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter("joints", joints), rclcpp::Parameter("short_names", short_names),
      rclcpp::Parameter("peak_hold", peak_hold)});
  return options;
}

class MotorPlotNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  // 条件が満たされるか、timeout が過ぎるまで回す。満たされたら true
  static bool SpinUntil(
    rclcpp::executors::SingleThreadedExecutor & executor, const std::function<bool()> & done,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(3000))
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some(std::chrono::milliseconds(10));
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return done();
  }

  // yaw_joint の effort を efforts の順に流し、plot/yaw/effort に出てきた値を順に返す。
  // gap は、1 つ流して出てくるのを待ったあと、次を流すまでの間
  static std::vector<float> YawOutputs(
    double peak_hold, const std::vector<double> & efforts, std::chrono::milliseconds gap)
  {
    auto node = std::make_shared<MotorPlotNode>(Options({"yaw_joint"}, {"yaw"}, peak_hold));
    auto helper = std::make_shared<rclcpp::Node>("motor_plot_node_test");
    std::vector<float> received;
    auto sub = helper->create_subscription<std_msgs::msg::Float32>(
      "plot/yaw/effort", 10,
      [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    auto pub = helper->create_publisher<sensor_msgs::msg::JointState>("motor_joint_states", 10);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(helper);
    const auto connected = [&]() {
        return pub->get_subscription_count() == 1 && sub->get_publisher_count() == 1;
      };
    if (!SpinUntil(executor, connected)) {
      return received;
    }
    for (size_t i = 0; i < efforts.size(); ++i) {
      if (i != 0) {
        std::this_thread::sleep_for(gap);
      }
      sensor_msgs::msg::JointState msg;
      msg.name = {"yaw_joint"};
      msg.effort = {efforts[i]};
      pub->publish(msg);
      if (!SpinUntil(executor, [&]() {return received.size() == i + 1;})) {
        break;
      }
    }
    return received;
  }
};

TEST_F(MotorPlotNodeTest, PublishesAbsoluteEffortPerJoint)
{
  auto node = std::make_shared<MotorPlotNode>(
    Options({"yaw_joint", "left_back_leg_joint"}, {"yaw", "leg_bl"}));
  auto helper = std::make_shared<rclcpp::Node>("motor_plot_node_test");
  std::map<std::string, std::vector<float>> received;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr> subs;
  for (const std::string name : {"yaw", "leg_bl"}) {
    subs.push_back(
      helper->create_subscription<std_msgs::msg::Float32>(
        "plot/" + name + "/effort", 10,
        [&received, name](const std_msgs::msg::Float32 & msg) {
          received[name].push_back(msg.data);
        }));
  }
  auto pub = helper->create_publisher<sensor_msgs::msg::JointState>("motor_joint_states", 10);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(helper);
  const auto connected = [&]() {
      return pub->get_subscription_count() == 1 && subs[0]->get_publisher_count() == 1 &&
             subs[1]->get_publisher_count() == 1;
    };
  ASSERT_TRUE(SpinUntil(executor, connected));

  sensor_msgs::msg::JointState msg;
  msg.name = {"left_back_leg_joint", "pitch_joint", "yaw_joint"};  // 並びはパラメータと違う
  msg.effort = {0.91, 0.2, -7.9};
  pub->publish(msg);
  const auto both_received = [&]() {
      return received["yaw"].size() == 1 && received["leg_bl"].size() == 1;
    };
  ASSERT_TRUE(SpinUntil(executor, both_received));
  EXPECT_FLOAT_EQ(received["yaw"][0], 7.9f);
  EXPECT_FLOAT_EQ(received["leg_bl"][0], 0.91f);
}

TEST_F(MotorPlotNodeTest, PublishesTemperaturePerJoint)
{
  auto node = std::make_shared<MotorPlotNode>(
    Options({"yaw_joint", "left_back_leg_joint"}, {"yaw", "leg_bl"}));
  auto helper = std::make_shared<rclcpp::Node>("motor_plot_node_test");
  std::map<std::string, std::vector<float>> received;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr> subs;
  for (const std::string name : {"yaw", "leg_bl"}) {
    subs.push_back(
      helper->create_subscription<std_msgs::msg::Float32>(
        "plot/" + name + "/temperature", 10,
        [&received, name](const std_msgs::msg::Float32 & msg) {
          received[name].push_back(msg.data);
        }));
  }
  auto pub = helper->create_publisher<rabbits_msgs::msg::MotorStatus>("motor_status", 10);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(helper);
  const auto connected = [&]() {
      return pub->get_subscription_count() == 1 && subs[0]->get_publisher_count() == 1 &&
             subs[1]->get_publisher_count() == 1;
    };
  ASSERT_TRUE(SpinUntil(executor, connected));

  rabbits_msgs::msg::MotorStatus msg;
  msg.name = {"left_back_leg_joint", "pitch_joint", "yaw_joint"};  // 並びはパラメータと違う
  msg.temperature = {52.5f, 33.0f, 41.0f};
  msg.error = {0, 0, 0};
  pub->publish(msg);
  const auto both_received = [&]() {
      return received["yaw"].size() == 1 && received["leg_bl"].size() == 1;
    };
  ASSERT_TRUE(SpinUntil(executor, both_received));
  EXPECT_FLOAT_EQ(received["yaw"][0], 41.0f);
  EXPECT_FLOAT_EQ(received["leg_bl"][0], 52.5f);
}

TEST_F(MotorPlotNodeTest, HoldsThePeakForPeakHoldSeconds)
{
  // 保持時間を十分長くして、山のあとの小さい値でも山の高さが出続けることを見る
  const std::vector<float> outputs =
    YawOutputs(30.0, {1.0, -7.9, 0.5, 0.2}, std::chrono::milliseconds(0));
  ASSERT_EQ(outputs.size(), 4u);
  EXPECT_FLOAT_EQ(outputs[0], 1.0f);
  EXPECT_FLOAT_EQ(outputs[1], 7.9f);
  EXPECT_FLOAT_EQ(outputs[2], 7.9f);
  EXPECT_FLOAT_EQ(outputs[3], 7.9f);
}

TEST_F(MotorPlotNodeTest, PeakGoesAwayAfterPeakHoldSeconds)
{
  const std::vector<float> outputs =
    YawOutputs(0.05, {-7.9, 0.5}, std::chrono::milliseconds(200));
  ASSERT_EQ(outputs.size(), 2u);
  EXPECT_FLOAT_EQ(outputs[0], 7.9f);
  EXPECT_FLOAT_EQ(outputs[1], 0.5f);
}

TEST_F(MotorPlotNodeTest, ZeroPeakHoldPassesValuesThrough)
{
  const std::vector<float> outputs =
    YawOutputs(0.0, {-7.9, 0.5}, std::chrono::milliseconds(0));
  ASSERT_EQ(outputs.size(), 2u);
  EXPECT_FLOAT_EQ(outputs[0], 7.9f);
  EXPECT_FLOAT_EQ(outputs[1], 0.5f);
}

TEST_F(MotorPlotNodeTest, NegativePeakHoldThrows)
{
  EXPECT_THROW(
    std::make_shared<MotorPlotNode>(Options({"yaw_joint"}, {"yaw"}, -0.1)),
    std::invalid_argument);
}

TEST_F(MotorPlotNodeTest, MismatchedParameterLengthsThrow)
{
  EXPECT_THROW(
    std::make_shared<MotorPlotNode>(Options({"yaw_joint", "pitch_joint"}, {"yaw"})),
    std::invalid_argument);
}

TEST_F(MotorPlotNodeTest, DuplicateShortNamesThrow)
{
  EXPECT_THROW(
    std::make_shared<MotorPlotNode>(Options({"yaw_joint", "pitch_joint"}, {"yaw", "yaw"})),
    std::invalid_argument);
}

TEST_F(MotorPlotNodeTest, EmptyJointListThrows)
{
  EXPECT_THROW(
    std::make_shared<MotorPlotNode>(
      Options(std::vector<std::string>{}, std::vector<std::string>{})),
    std::invalid_argument);
}

}  // namespace
