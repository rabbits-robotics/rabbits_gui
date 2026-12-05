// OdometryIntegrator: 車輪 4 つの実測の角速度と IMU のヨーから、床の上の位置と向きを積分する。参考程度の精度
// （車輪の滑りは入らない）。bag の焼き込みで、頭から順に通して使う。メッセージの復号はしない。
//   - 始点は原点、向き 0
//   - 並進は、車輪の速度を rabcl の OmniDrive::CalcBodyVel で車体の速度にして、向きで回して足す
//   - 向きは、IMU が直近 imu_timeout_ns に届いていれば「IMU のヨー − そのときの首 Yaw」（IMU は首の先にある）。
//     IMU が届き始めたときは、imu_settle_ns だけ続くのを待ってから、その時点の向きが変わらないようにつなぎ直す
//     （復電で IMU のヨーは 0 に戻り、届き始めの値は当てにならない）。
//     届いていなければ、車輪から出した旋回速度を積分する
//   - 車輪の速度の間隔が max_step_ns を超えたら、その間は積分しない（電源断のあいだ、位置を保つ）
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

  // どれも時刻の昇順で呼ぶ
  void OnNeckYaw(int64_t t_ns, double yaw);  // 首 Yaw の実角 [rad]
  void OnImuYaw(int64_t t_ns, double yaw);   // IMU のヨー [rad]。そのときの首 Yaw を引いて、胴体の向きにする
  // 車輪 4 つ（FR, FL, BR, BL）の実測の角速度 [rad/s]。位置を進めて、その時刻の位置を返す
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

  double neck_yaw_ = 0.0;
  bool has_imu_ = false;
  int64_t last_imu_ns_ = 0;
  int64_t imu_stream_start_ns_ = 0;  // いま続いている IMU の列が始まった時刻
  double imu_body_yaw_ = 0.0;  // IMU のヨー − そのときの首 Yaw
  bool imu_used_ = false;      // 前の OnWheels で IMU を使った
  double imu_offset_ = 0.0;    // imu_body_yaw_ に足して、積分してきた向きにつなぐ量
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__ODOMETRY_INTEGRATOR_HPP_
