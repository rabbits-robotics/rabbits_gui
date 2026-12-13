// OdometryIntegrator: 車輪 4 つの実測の角速度から、床の上の位置と向きを積分する。参考程度の精度
// （車輪の滑りは入らないので、長く走るほど、また旋回するほど、実際からずれる）。
// bag の焼き込みで、頭から順に通して使う。メッセージの復号はしない。
//   - 始点は原点、向き 0
//   - 車輪の速度に wheel_velocity_offset を足してから（フィードバックの量子化の補正。既定は 0）、
//     rabcl の OmniDrive::CalcBodyVel で車体の速度（前後、左右、旋回）にする
//   - 向きは、旋回速度の積分。IMU は使わない（IMU は首の先にあり、首の角度を引いて胴体の向きにすると、
//     2 つの届く時刻のずれで、旋回中の向きが揺れて見えるため）
//   - 位置は、前後・左右の速度を向きで回して足す
//   - 車輪の速度の間隔が max_step_ns を超えたら、その間は積分しない（電源断のあいだ、位置と向きを保つ）
//   - 車輪の速度に NaN / inf があれば、そのメッセージでは位置も向きも進めない
#ifndef RABBITS_GUI__CORE__ODOMETRY_INTEGRATOR_HPP_
#define RABBITS_GUI__CORE__ODOMETRY_INTEGRATOR_HPP_

#include <array>
#include <cstdint>
#include <vector>

#include <rabcl/controller/omni_drive.hpp>

#include "rabbits_gui/types/odometry_types.hpp"

namespace rabbits_gui
{

class OdometryIntegrator
{
public:
  // start_ns: 再生用 bag の始点。ここから、最初の車輪の速度が届くまでは、原点を出し続ける。
  // wheel_d、body_d が 0 以下なら std::invalid_argument
  OdometryIntegrator(const OdometryConfig & config, int64_t start_ns);

  // 車輪 4 つ（FR, FL, BR, BL）の実測の角速度 [rad/s]。位置と向きを進めて、その時刻の値を返す。時刻の昇順で呼ぶ
  OdometryPose OnWheels(int64_t t_ns, const std::array<double, 4> & velocity);
  // 最後に位置を出した時刻（OnWheels の戻り値か、ここで足したもの。最初は start_ns）から hold_period_ns ごとに、
  // t_ns 以前のぶんの「最後の位置」を out に足す。車輪の速度が 10 ms ごとに届いている間は、何も足さない
  void HoldTo(int64_t t_ns, std::vector<OdometryPose> & out);

private:
  OdometryConfig config_;
  rabcl::OmniDrive omni_;

  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
  int64_t last_output_ns_;

  bool has_wheels_ = false;
  int64_t last_wheels_ns_ = 0;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__ODOMETRY_INTEGRATOR_HPP_
