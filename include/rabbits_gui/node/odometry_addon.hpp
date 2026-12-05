// OdometryAddon: 焼き込みに付けて、オドメトリ（床の上の位置と向き）の TF を足す部品。
// bag のメッセージを復号して OdometryIntegrator に渡し、出てきた位置を tf2_msgs/TFMessage にして返す。
//   - joint_states: 車輪 4 つの velocity（名前で引く）。
//     車輪が 4 つそろわないメッセージでは、位置を進めない（最後の位置の TF は出す）
//   - それ以外のトピックと、復号できないメッセージは無視する
// 1 つのメッセージに、odom → base_position（位置だけ）と base_position → base_footprint（ヨーだけ）の 2 つを入れる。
// 位置だけのフレームを挟むのは、rviz の視点が「位置だけ」を追えるようにするため（機体が回っても画面は回らない）。
// joint_states が届かない間は、最後の位置を 0.1 秒ごとに出し続ける（固定フレームが odom なので、
// これが無いと、機体が止まっていた区間でモデルが表示から消える）
#ifndef RABBITS_GUI__NODE__ODOMETRY_ADDON_HPP_
#define RABBITS_GUI__NODE__ODOMETRY_ADDON_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rabbits_gui/core/odometry_integrator.hpp"
#include "rabbits_gui/core/replay_bake.hpp"
#include "rabbits_gui/types/odometry_types.hpp"
#include "rabbits_gui/types/replay_types.hpp"

namespace rabbits_gui
{

struct OdometryAddonConfig
{
  // false にすると、位置を積分せず、原点に固定の TF を 0.1 秒ごとに出す（定数と関節名は要らない）。
  // 再生の rviz 設定は固定フレームが odom なので、オドメトリなしで焼き込んだ再生用 bag でも、これでモデルが出る
  bool integrate = true;
  OdometryConfig odometry;
  std::vector<std::string> wheel_joints;  // FR, FL, BR, BL の順の関節名
  std::string joint_states_topic = "/joint_states";
  std::string output_topic = "/tf";
  std::string odom_frame = "odom";
  std::string position_frame = "base_position";
  std::string footprint_frame = "base_footprint";
};

class OdometryAddon : public BakeAddon
{
public:
  // 位置を積分する設定で、wheel_joints が 4 つでない、wheel_d / body_d が 0 以下なら std::invalid_argument
  explicit OdometryAddon(const OdometryAddonConfig & config);

  std::vector<AddedTopic> Topics() const override;
  void Begin(const ScanResult & scan) override;
  void OnMessage(
    const std::string & topic, int64_t t_ns, const uint8_t * data, size_t size,
    std::vector<AddedMessage> & out) override;
  void End(int64_t end_ns, std::vector<AddedMessage> & out) override;

private:
  // 位置を TF のメッセージにして out に足す
  void Add(const OdometryPose & pose, std::vector<AddedMessage> & out) const;
  // t_ns までの「止まっている間」のぶんを out に足す
  void Hold(int64_t t_ns, std::vector<AddedMessage> & out);

  OdometryAddonConfig config_;
  std::unique_ptr<OdometryIntegrator> integrator_;  // 位置を積分しない設定では空
  bool begun_ = false;
  int64_t fixed_last_ns_ = 0;  // 位置を積分しない設定で、最後に TF を出した時刻
  std::vector<OdometryPose> held_;  // 使い回しの作業用
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__NODE__ODOMETRY_ADDON_HPP_
