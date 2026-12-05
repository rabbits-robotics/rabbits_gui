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

#include "rabbits_gui/node/motor_plot_node.hpp"

namespace
{

using rabbits_gui::MotorPlotNode;

rclcpp::NodeOptions Options(
  const std::vector<std::string> & joints, const std::vector<std::string> & short_names)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter("joints", joints), rclcpp::Parameter("short_names", short_names)});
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
