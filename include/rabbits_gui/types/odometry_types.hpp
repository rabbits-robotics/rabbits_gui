// オドメトリ（車輪の実測から出す、床の上の位置と向き）で受け渡すデータの型。処理は持たない
#ifndef RABBITS_GUI__TYPES__ODOMETRY_TYPES_HPP_
#define RABBITS_GUI__TYPES__ODOMETRY_TYPES_HPP_

#include <cstdint>

namespace rabbits_gui
{

struct OdometryConfig
{
  double wheel_d = 0.0;      // [m] 車輪径
  double body_d = 0.0;       // [m] 車輪の接地点の配置径
  double wheel_sign = 1.0;   // 車輪の回転向き（ファームの WHEEL_SIGN）
  double rot_sign = 1.0;     // ミキサーに渡す旋回速度の符号（ファームの CHASSIS_ROT_SIGN）
  // [rad/s] 車輪の velocity に足す補正。モータのフィードバックが速度を切り捨てで量子化していると、
  // 止まっていても 4 輪が同じ小さな負の値になり、そのまま積分すると向きが回り続ける。刻みの半分を足して打ち消す
  double wheel_velocity_offset = 0.0;
  int64_t max_step_ns = 100'000'000;     // 車輪の速度の間隔がこれを超えたら、その間は積分しない
  int64_t hold_period_ns = 100'000'000;  // 車輪の速度が届かない間、最後の位置を出し続ける間隔
};

struct OdometryPose
{
  int64_t t_ns;
  double x;    // [m] odom での位置
  double y;
  double yaw;  // [rad] odom での向き（−π〜π）
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__TYPES__ODOMETRY_TYPES_HPP_
