#include "rabbits_gui/node/player_client.hpp"

namespace rabbits_gui
{

using BurstSrv = rosbag2_interfaces::srv::Burst;
using GetRateSrv = rosbag2_interfaces::srv::GetRate;
using IsPausedSrv = rosbag2_interfaces::srv::IsPaused;
using PauseSrv = rosbag2_interfaces::srv::Pause;
using ResumeSrv = rosbag2_interfaces::srv::Resume;
using SeekSrv = rosbag2_interfaces::srv::Seek;
using SetRateSrv = rosbag2_interfaces::srv::SetRate;

PlayerClient::PlayerClient(rclcpp::Node::SharedPtr node, const std::string & player_node)
: state_(std::make_shared<State>()),
  seek_(node->create_client<SeekSrv>(player_node + "/seek")),
  burst_(node->create_client<BurstSrv>(player_node + "/burst")),
  pause_(node->create_client<PauseSrv>(player_node + "/pause")),
  resume_(node->create_client<ResumeSrv>(player_node + "/resume")),
  set_rate_(node->create_client<SetRateSrv>(player_node + "/set_rate")),
  is_paused_(node->create_client<IsPausedSrv>(player_node + "/is_paused")),
  get_rate_(node->create_client<GetRateSrv>(player_node + "/get_rate"))
{
}

bool PlayerClient::Available() const
{
  return seek_->service_is_ready() && burst_->service_is_ready() &&
         pause_->service_is_ready() && resume_->service_is_ready() &&
         set_rate_->service_is_ready() && is_paused_->service_is_ready() &&
         get_rate_->service_is_ready();
}

void PlayerClient::Seek(int64_t t_ns)
{
  if (!Available()) {
    return;
  }
  auto request = std::make_shared<SeekSrv::Request>();
  request->time.sec = static_cast<int32_t>(t_ns / 1'000'000'000);
  request->time.nanosec = static_cast<uint32_t>(t_ns % 1'000'000'000);
  seek_->async_send_request(
    request,
    [state = state_, burst = burst_](rclcpp::Client<SeekSrv>::SharedFuture future) {
      if (!future.get()->success || !state->paused || !burst->service_is_ready()) {
        return;
      }
      auto burst_request = std::make_shared<BurstSrv::Request>();
      burst_request->num_messages = BURST_MESSAGES;
      burst->async_send_request(burst_request, [](rclcpp::Client<BurstSrv>::SharedFuture) {});
    });
}

void PlayerClient::SetPaused(bool paused)
{
  if (!Available()) {
    return;
  }
  if (paused) {
    pause_->async_send_request(
      std::make_shared<PauseSrv::Request>(),
      [state = state_](rclcpp::Client<PauseSrv>::SharedFuture) {state->paused = true;});
  } else {
    resume_->async_send_request(
      std::make_shared<ResumeSrv::Request>(),
      [state = state_](rclcpp::Client<ResumeSrv>::SharedFuture) {state->paused = false;});
  }
}

void PlayerClient::SetRate(double rate)
{
  if (!Available()) {
    return;
  }
  auto request = std::make_shared<SetRateSrv::Request>();
  request->rate = rate;
  set_rate_->async_send_request(
    request,
    [state = state_, rate](rclcpp::Client<SetRateSrv>::SharedFuture future) {
      if (future.get()->success) {
        state->rate = rate;
      }
    });
}

void PlayerClient::Refresh()
{
  if (!Available()) {
    return;
  }
  is_paused_->async_send_request(
    std::make_shared<IsPausedSrv::Request>(),
    [state = state_](rclcpp::Client<IsPausedSrv>::SharedFuture future) {
      state->paused = future.get()->paused;
    });
  get_rate_->async_send_request(
    std::make_shared<GetRateSrv::Request>(),
    [state = state_](rclcpp::Client<GetRateSrv>::SharedFuture future) {
      state->rate = future.get()->rate;
    });
}

}  // namespace rabbits_gui
