#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_interfaces/srv/burst.hpp>
#include <rosbag2_interfaces/srv/get_rate.hpp>
#include <rosbag2_interfaces/srv/is_paused.hpp>
#include <rosbag2_interfaces/srv/pause.hpp>
#include <rosbag2_interfaces/srv/resume.hpp>
#include <rosbag2_interfaces/srv/seek.hpp>
#include <rosbag2_interfaces/srv/set_rate.hpp>

#include "rabbits_gui/node/player_client.hpp"

namespace
{

using rabbits_gui::PlayerClient;
using rosbag2_interfaces::srv::Burst;
using rosbag2_interfaces::srv::GetRate;
using rosbag2_interfaces::srv::IsPaused;
using rosbag2_interfaces::srv::Pause;
using rosbag2_interfaces::srv::Resume;
using rosbag2_interfaces::srv::Seek;
using rosbag2_interfaces::srv::SetRate;

// rosbag2 のプレーヤーの代わり。受けた要求を記録し、paused と rate を内部に持つ
class FakePlayer
{
public:
  FakePlayer(const std::string & name, bool paused, double rate)
  : paused_(paused), rate_(rate), node_(std::make_shared<rclcpp::Node>(name))
  {
    seek_ = node_->create_service<Seek>(
      "~/seek",
      [this](const std::shared_ptr<Seek::Request> request,
      std::shared_ptr<Seek::Response> response) {
        calls.push_back("seek");
        seek_sec.push_back(request->time.sec);
        seek_nanosec.push_back(request->time.nanosec);
        response->success = seek_ok;
      });
    burst_ = node_->create_service<Burst>(
      "~/burst",
      [this](const std::shared_ptr<Burst::Request> request,
      std::shared_ptr<Burst::Response> response) {
        calls.push_back("burst");
        burst_counts.push_back(request->num_messages);
        response->actually_burst = request->num_messages;
      });
    pause_ = node_->create_service<Pause>(
      "~/pause",
      [this](const std::shared_ptr<Pause::Request>, std::shared_ptr<Pause::Response>) {
        calls.push_back("pause");
        paused_ = true;
      });
    resume_ = node_->create_service<Resume>(
      "~/resume",
      [this](const std::shared_ptr<Resume::Request>, std::shared_ptr<Resume::Response>) {
        calls.push_back("resume");
        paused_ = false;
      });
    set_rate_ = node_->create_service<SetRate>(
      "~/set_rate",
      [this](const std::shared_ptr<SetRate::Request> request,
      std::shared_ptr<SetRate::Response> response) {
        calls.push_back("set_rate");
        response->success = request->rate > 0.0;
        if (response->success) {
          rate_ = request->rate;
        }
      });
    is_paused_ = node_->create_service<IsPaused>(
      "~/is_paused",
      [this](const std::shared_ptr<IsPaused::Request>,
      std::shared_ptr<IsPaused::Response> response) {
        calls.push_back("is_paused");
        response->paused = paused_;
      });
    get_rate_ = node_->create_service<GetRate>(
      "~/get_rate",
      [this](const std::shared_ptr<GetRate::Request>,
      std::shared_ptr<GetRate::Response> response) {
        calls.push_back("get_rate");
        response->rate = rate_;
      });
  }

  rclcpp::Node::SharedPtr node() const {return node_;}
  double rate() const {return rate_;}
  size_t Count(const std::string & call) const
  {
    size_t n = 0;
    for (const std::string & c : calls) {
      n += c == call ? 1 : 0;
    }
    return n;
  }

  std::vector<std::string> calls;  // 受けた順
  std::vector<int32_t> seek_sec;
  std::vector<uint32_t> seek_nanosec;
  std::vector<uint64_t> burst_counts;
  bool seek_ok = true;

private:
  bool paused_;
  double rate_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<Seek>::SharedPtr seek_;
  rclcpp::Service<Burst>::SharedPtr burst_;
  rclcpp::Service<Pause>::SharedPtr pause_;
  rclcpp::Service<Resume>::SharedPtr resume_;
  rclcpp::Service<SetRate>::SharedPtr set_rate_;
  rclcpp::Service<IsPaused>::SharedPtr is_paused_;
  rclcpp::Service<GetRate>::SharedPtr get_rate_;
};

class PlayerClientTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    // テストごとに名前を変える（前のテストのノードの発見情報が残っていても混ざらない）
    const std::string test = ::testing::UnitTest::GetInstance()->current_test_info()->name();
    player_name_ = "fake_player_" + test;
    node_ = std::make_shared<rclcpp::Node>("player_client_test_" + test);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    client_ = std::make_unique<PlayerClient>(node_, "/" + player_name_);
  }

  void TearDown() override
  {
    client_.reset();
    StopPlayer();
    executor_.reset();
    node_.reset();
  }

  void StartPlayer(bool paused = true, double rate = 1.0)
  {
    player_ = std::make_unique<FakePlayer>(player_name_, paused, rate);
    executor_->add_node(player_->node());
    ASSERT_TRUE(SpinUntil([this]() {return client_->Available();}));
  }

  void StopPlayer()
  {
    if (player_) {
      executor_->remove_node(player_->node());
      player_.reset();
    }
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

  // 「起きないこと」を確かめるために、しばらく回す
  void SpinFor(std::chrono::milliseconds duration)
  {
    SpinUntil([]() {return false;}, duration);
  }

  std::string player_name_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::unique_ptr<PlayerClient> client_;
  std::unique_ptr<FakePlayer> player_;
};

TEST_F(PlayerClientTest, UnavailableWithoutPlayer)
{
  SpinFor(std::chrono::milliseconds(300));
  EXPECT_FALSE(client_->Available());
  EXPECT_NO_THROW(client_->Seek(1796307469864720539));
  EXPECT_NO_THROW(client_->SetPaused(false));
  EXPECT_NO_THROW(client_->SetRate(2.0));
  EXPECT_NO_THROW(client_->Refresh());
  SpinFor(std::chrono::milliseconds(100));
  EXPECT_TRUE(client_->paused());        // 初期値のまま
  EXPECT_DOUBLE_EQ(client_->rate(), 1.0);
}

TEST_F(PlayerClientTest, SeekSendsTime)
{
  StartPlayer();
  client_->Seek(1796307469864720539);
  ASSERT_TRUE(SpinUntil([this]() {return player_->Count("seek") == 1;}));
  EXPECT_EQ(player_->seek_sec[0], 1796307469);
  EXPECT_EQ(player_->seek_nanosec[0], 864720539u);
}

TEST_F(PlayerClientTest, SeekWhilePausedBursts)
{
  StartPlayer(true);
  client_->Refresh();
  ASSERT_TRUE(SpinUntil([this]() {return player_->Count("is_paused") == 1;}));
  SpinFor(std::chrono::milliseconds(100));
  ASSERT_TRUE(client_->paused());
  client_->Seek(1796307469864720539);
  ASSERT_TRUE(SpinUntil([this]() {return player_->Count("burst") == 1;}));
  EXPECT_EQ(player_->burst_counts[0], PlayerClient::BURST_MESSAGES);
  EXPECT_EQ(PlayerClient::BURST_MESSAGES, 60u);
  // seek のあとに burst
  const auto seek = std::find(player_->calls.begin(), player_->calls.end(), "seek");
  const auto burst = std::find(player_->calls.begin(), player_->calls.end(), "burst");
  EXPECT_LT(seek, burst);
  SpinFor(std::chrono::milliseconds(200));
  EXPECT_EQ(player_->Count("burst"), 1u);  // 1 回だけ
}

TEST_F(PlayerClientTest, SeekWhilePlayingDoesNotBurst)
{
  StartPlayer(false);
  client_->Refresh();
  ASSERT_TRUE(SpinUntil([this]() {return !client_->paused();}));
  client_->Seek(1796307469864720539);
  ASSERT_TRUE(SpinUntil([this]() {return player_->Count("seek") == 1;}));
  SpinFor(std::chrono::milliseconds(300));
  EXPECT_EQ(player_->Count("burst"), 0u);
}

TEST_F(PlayerClientTest, FailedSeekDoesNotBurst)
{
  StartPlayer(true);
  player_->seek_ok = false;
  client_->Seek(1796307469864720539);
  ASSERT_TRUE(SpinUntil([this]() {return player_->Count("seek") == 1;}));
  SpinFor(std::chrono::milliseconds(300));
  EXPECT_EQ(player_->Count("burst"), 0u);
}

TEST_F(PlayerClientTest, SetPausedCallsPauseAndResume)
{
  StartPlayer(true);
  client_->SetPaused(false);
  ASSERT_TRUE(SpinUntil([this]() {return !client_->paused();}));
  EXPECT_EQ(player_->Count("resume"), 1u);
  EXPECT_EQ(player_->Count("pause"), 0u);
  client_->SetPaused(true);
  ASSERT_TRUE(SpinUntil([this]() {return client_->paused();}));
  EXPECT_EQ(player_->Count("resume"), 1u);
  EXPECT_EQ(player_->Count("pause"), 1u);
}

TEST_F(PlayerClientTest, SetRateUpdatesRate)
{
  StartPlayer();
  client_->SetRate(0.25);
  ASSERT_TRUE(SpinUntil([this]() {return client_->rate() == 0.25;}));
  EXPECT_DOUBLE_EQ(player_->rate(), 0.25);
}

TEST_F(PlayerClientTest, RejectedRateKeepsOldRate)
{
  StartPlayer();
  client_->SetRate(0.0);  // プレーヤーは 0 以下を断る
  ASSERT_TRUE(SpinUntil([this]() {return player_->Count("set_rate") == 1;}));
  SpinFor(std::chrono::milliseconds(200));
  EXPECT_DOUBLE_EQ(client_->rate(), 1.0);
}

TEST_F(PlayerClientTest, RefreshReadsState)
{
  StartPlayer(false, 2.0);
  client_->Refresh();
  ASSERT_TRUE(SpinUntil([this]() {return !client_->paused() && client_->rate() == 2.0;}));
}

TEST_F(PlayerClientTest, PlayerDisappears)
{
  StartPlayer();
  StopPlayer();
  ASSERT_TRUE(
    SpinUntil([this]() {return !client_->Available();}, std::chrono::milliseconds(10000)));
  EXPECT_NO_THROW(client_->Seek(1796307469864720539));
  EXPECT_NO_THROW(client_->Refresh());
  SpinFor(std::chrono::milliseconds(100));
}

}  // namespace
