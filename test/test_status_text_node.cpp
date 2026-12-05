#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rabbits_msgs/msg/game_data_robot.hpp>
#include <rabbits_msgs/msg/reference_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "rabbits_gui/node/status_text_node.hpp"

namespace
{

using rabbits_gui::StatusTextNode;

class StatusTextNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<StatusTextNode>();
    helper_ = std::make_shared<rclcpp::Node>("status_text_node_test");
    sub_ = helper_->create_subscription<std_msgs::msg::String>(
      "status_text", 10,
      [this](const std_msgs::msg::String & msg) {received_.push_back(msg.data);});
    reference_pub_ =
      helper_->create_publisher<rabbits_msgs::msg::ReferenceCommand>("reference_command", 10);
    robot_pub_ = helper_->create_publisher<rabbits_msgs::msg::GameDataRobot>("game_data_robot", 10);
    executor_.add_node(node_);
    executor_.add_node(helper_);
  }

  // 条件が満たされるか、timeout が過ぎるまで回す。満たされたら true
  bool SpinUntil(
    const std::function<bool()> & done,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(3000))
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return done();
  }

  bool Received(const std::string & text) const
  {
    for (const std::string & r : received_) {
      if (r == text) {
        return true;
      }
    }
    return false;
  }

  std::shared_ptr<StatusTextNode> node_;
  rclcpp::Node::SharedPtr helper_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<rabbits_msgs::msg::ReferenceCommand>::SharedPtr reference_pub_;
  rclcpp::Publisher<rabbits_msgs::msg::GameDataRobot>::SharedPtr robot_pub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<std::string> received_;
};

TEST_F(StatusTextNodeTest, DashesBeforeAnyMessage)
{
  const auto dashes = [this]() {return Received("モード: --\nHP -- / --   熱量 -- / --");};
  ASSERT_TRUE(SpinUntil(dashes));
}

TEST_F(StatusTextNodeTest, PublishesTwoLines)
{
  const auto connected = [this]() {
      return reference_pub_->get_subscription_count() == 1 &&
             robot_pub_->get_subscription_count() == 1 && sub_->get_publisher_count() == 1;
    };
  ASSERT_TRUE(SpinUntil(connected));

  rabbits_msgs::msg::ReferenceCommand reference;
  reference.mode_name = {"load", "fire", "speed", "chassis", "stabilize"};
  reference.mode_value = {0, 0, 1, 1, 1};  // chassis = 1（無限回転）
  reference.body_height = 0.75f;
  rabbits_msgs::msg::GameDataRobot robot;
  robot.current_hp = 180;
  robot.max_hp = 200;
  robot.current_heat = 40;
  robot.max_heat = 90;
  reference_pub_->publish(reference);
  robot_pub_->publish(robot);
  const auto shown = [this]() {return Received("モード: 無限回転\nHP 180 / 200   熱量 40 / 90");};
  ASSERT_TRUE(SpinUntil(shown));
}

TEST_F(StatusTextNodeTest, GoesBackToDashesWhenMessagesStop)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("timeout", 0.3)});
  executor_.remove_node(node_);
  node_ = std::make_shared<StatusTextNode>(options);
  executor_.add_node(node_);
  const auto connected = [this]() {return robot_pub_->get_subscription_count() == 1;};
  ASSERT_TRUE(SpinUntil(connected));

  rabbits_msgs::msg::GameDataRobot robot;
  robot.current_hp = 180;
  robot.max_hp = 200;
  robot_pub_->publish(robot);
  const auto has_hp = [this]() {
      return !received_.empty() && received_.back().find("HP 180 / 200") != std::string::npos;
    };
  ASSERT_TRUE(SpinUntil(has_hp));
  // 送るのをやめると、timeout（0.3 秒）のあと -- に戻る
  const auto dashes = [this]() {
      return !received_.empty() && received_.back().find("HP -- / --") != std::string::npos;
    };
  ASSERT_TRUE(SpinUntil(dashes));
}

}  // namespace
