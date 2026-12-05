#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include <rabcl/controller/omni_drive.hpp>

#include "rabbits_gui/core/odometry_integrator.hpp"
#include "rabbits_gui/types/odometry_types.hpp"

namespace
{

using rabbits_gui::OdometryConfig;
using rabbits_gui::OdometryIntegrator;
using rabbits_gui::OdometryPose;

constexpr int64_t START = 1'796'000'000'000'000'000;
constexpr int64_t TICK = 10'000'000;
constexpr double WHEEL_D = 0.075;
constexpr double BODY_D = 0.328;

// 秒 → ns
int64_t S(double seconds)
{
  return std::llround(seconds * 1e9);
}

OdometryConfig Config()
{
  OdometryConfig c;
  c.wheel_d = WHEEL_D;
  c.body_d = BODY_D;
  c.imu_settle_ns = 0;  // IMU を届いた瞬間から使う（落ち着くのを待つ決まりは、専用のテストで見る）
  return c;
}

// 車体の速度（vx, vy [m/s]、wz [rad/s]）で走っているときの、車輪 4 つの角速度
std::array<double, 4> Wheels(double vx, double vy, double wz)
{
  rabcl::OmniDrive omni(WHEEL_D, BODY_D);
  std::array<double, 4> w = {0.0, 0.0, 0.0, 0.0};
  omni.CalcVel(vx, vy, wz, w[0], w[1], w[2], w[3]);
  return w;
}

// from_s から to_s まで、10 ms ごとに車輪の速度を入れる。最後の位置を返す
OdometryPose Drive(
  OdometryIntegrator & odometry, double vx, double vy, double wz, double from_s, double to_s)
{
  OdometryPose pose = {};
  for (int64_t t = START + S(from_s); t <= START + S(to_s); t += TICK) {
    pose = odometry.OnWheels(t, Wheels(vx, vy, wz));
  }
  return pose;
}

double Diff(double a, double b)
{
  return std::remainder(a - b, 2.0 * M_PI);
}

TEST(OdometryIntegrator, StartsAtOrigin)
{
  OdometryIntegrator odometry(Config(), START);
  const OdometryPose pose = odometry.OnWheels(START + TICK, Wheels(0.5, 0.0, 0.0));
  EXPECT_EQ(pose.t_ns, START + TICK);
  EXPECT_DOUBLE_EQ(pose.x, 0.0);
  EXPECT_DOUBLE_EQ(pose.y, 0.0);
  EXPECT_DOUBLE_EQ(pose.yaw, 0.0);
}

TEST(OdometryIntegrator, ForwardMovesAlongX)
{
  OdometryIntegrator odometry(Config(), START);
  const OdometryPose pose = Drive(odometry, 0.5, 0.0, 0.0, 0.0, 2.0);
  EXPECT_NEAR(pose.x, 1.0, 0.01);
  EXPECT_NEAR(pose.y, 0.0, 1e-6);
  EXPECT_NEAR(pose.yaw, 0.0, 1e-6);
}

TEST(OdometryIntegrator, SidewaysMovesAlongY)
{
  OdometryIntegrator odometry(Config(), START);
  const OdometryPose pose = Drive(odometry, 0.0, 0.3, 0.0, 0.0, 2.0);
  EXPECT_NEAR(pose.x, 0.0, 1e-6);
  EXPECT_NEAR(pose.y, 0.6, 0.01);
}

TEST(OdometryIntegrator, RotationTurnsInPlaceWithoutImu)
{
  OdometryIntegrator odometry(Config(), START);
  const OdometryPose pose = Drive(odometry, 0.0, 0.0, 1.0, 0.0, 1.0);
  EXPECT_NEAR(pose.yaw, 1.0, 0.01);
  EXPECT_NEAR(pose.x, 0.0, 1e-3);
  EXPECT_NEAR(pose.y, 0.0, 1e-3);
}

TEST(OdometryIntegrator, ForwardAfterTurnMovesAlongNewHeading)
{
  OdometryIntegrator odometry(Config(), START);
  Drive(odometry, 0.0, 0.0, M_PI / 2.0, 0.0, 1.0);  // 向き π/2（左）
  const OdometryPose pose = Drive(odometry, 0.5, 0.0, 0.0, 1.01, 2.01);
  EXPECT_NEAR(pose.yaw, M_PI / 2.0, 0.02);
  EXPECT_NEAR(pose.x, 0.0, 0.01);
  EXPECT_NEAR(pose.y, 0.5, 0.01);
}

TEST(OdometryIntegrator, WheelSignAndRotSignAreApplied)
{
  OdometryIntegrator plain(Config(), START);
  OdometryConfig signed_config = Config();
  signed_config.wheel_sign = -1.0;
  signed_config.rot_sign = -1.0;
  OdometryIntegrator flipped(signed_config, START);
  OdometryPose a = {};
  OdometryPose b = {};
  for (int64_t t = START; t <= START + S(2.0); t += TICK) {
    a = plain.OnWheels(t, Wheels(0.4, -0.2, 0.8));
    // ファームは、旋回に rot_sign を掛けてミキサーに通し、出てきた車輪の速度に wheel_sign を掛ける
    std::array<double, 4> w = Wheels(0.4, -0.2, -0.8);
    for (double & v : w) {
      v = -v;
    }
    b = flipped.OnWheels(t, w);
  }
  EXPECT_GT(std::hypot(a.x, a.y), 0.3);  // 中身のある比較になっていること
  EXPECT_NEAR(b.x, a.x, 1e-9);
  EXPECT_NEAR(b.y, a.y, 1e-9);
  EXPECT_NEAR(Diff(b.yaw, a.yaw), 0.0, 1e-9);
}

TEST(OdometryIntegrator, ImuHeadingIsUsedWhenFresh)
{
  OdometryIntegrator odometry(Config(), START);
  OdometryPose pose = {};
  for (int64_t t = START; t <= START + S(1.0); t += TICK) {
    odometry.OnNeckYaw(t, 0.0);
    odometry.OnImuYaw(t, 0.5 * (t - START) * 1e-9);
    pose = odometry.OnWheels(t, Wheels(0.0, 0.0, 1.0));
  }
  EXPECT_NEAR(pose.yaw, 0.5, 0.01);  // 車輪は 1.0 rad 回ったと言っているが、IMU を取る
}

TEST(OdometryIntegrator, NeckYawIsSubtractedFromImu)
{
  OdometryIntegrator odometry(Config(), START);
  OdometryPose pose = {};
  for (int64_t t = START; t <= START + S(1.0); t += TICK) {
    // 頭は地面に対して動かず（IMU のヨー 0）、首が −1.0 rad へ回る = 胴体が +1.0 rad 回った
    odometry.OnNeckYaw(t, -1.0 * (t - START) * 1e-9);
    odometry.OnImuYaw(t, 0.0);
    pose = odometry.OnWheels(t, Wheels(0.0, 0.0, 0.0));
  }
  EXPECT_NEAR(pose.yaw, 1.0, 0.01);
}

TEST(OdometryIntegrator, ImuRestartDoesNotJumpHeading)
{
  OdometryIntegrator odometry(Config(), START);
  OdometryPose pose = {};
  for (int64_t t = START; t <= START + S(1.0); t += TICK) {
    odometry.OnNeckYaw(t, 0.0);
    odometry.OnImuYaw(t, 1.2 * (t - START) * 1e-9);
    pose = odometry.OnWheels(t, Wheels(0.0, 0.0, 0.0));
  }
  EXPECT_NEAR(pose.yaw, 1.2, 0.01);
  // IMU が 1 秒止まる（復電）。車輪も止まっている
  const OdometryPose before = Drive(odometry, 0.0, 0.0, 0.0, 1.01, 2.0);
  EXPECT_NEAR(before.yaw, 1.2, 0.01);
  // IMU のヨーが 0 から届き始める
  for (int64_t t = START + S(2.01); t <= START + S(3.0); t += TICK) {
    odometry.OnNeckYaw(t, 0.0);
    odometry.OnImuYaw(t, 0.0);
    pose = odometry.OnWheels(t, Wheels(0.0, 0.0, 0.0));
    EXPECT_LT(std::fabs(Diff(pose.yaw, before.yaw)), 0.01) << "at " << (t - START) * 1e-9 << " s";
  }
  // つないだあとは、IMU の変化分を追う
  odometry.OnImuYaw(START + S(3.01), 0.3);
  pose = odometry.OnWheels(START + S(3.01), Wheels(0.0, 0.0, 0.0));
  EXPECT_NEAR(pose.yaw, 1.5, 0.01);
}

TEST(OdometryIntegrator, ImuTimeoutFallsBackToWheels)
{
  OdometryIntegrator odometry(Config(), START);
  OdometryPose pose = {};
  for (int64_t t = START; t <= START + S(1.0); t += TICK) {
    odometry.OnNeckYaw(t, 0.0);
    odometry.OnImuYaw(t, 0.5 * (t - START) * 1e-9);  // 最後の IMU は 1.0 秒
    pose = odometry.OnWheels(t, Wheels(0.0, 0.0, 1.0));
  }
  double last = pose.yaw;
  for (int64_t t = START + S(1.01); t <= START + S(2.5); t += TICK) {
    pose = odometry.OnWheels(t, Wheels(0.0, 0.0, 1.0));
    const double step = Diff(pose.yaw, last);
    EXPECT_LT(std::fabs(step), 0.02) << "jump at " << (t - START) * 1e-9 << " s";
    if (t > START + S(1.6)) {
      EXPECT_NEAR(step, 0.01, 1e-4) << "at " << (t - START) * 1e-9 << " s";  // 1.0 rad/s × 10 ms
    } else if (t <= START + S(1.5)) {
      EXPECT_NEAR(step, 0.0, 1e-9) << "at " << (t - START) * 1e-9 << " s";  // まだ IMU を信じる
    }
    last = pose.yaw;
  }
}

TEST(OdometryIntegrator, FirstImuSamplesAfterStartAreNotTrusted)
{
  // 実機の復電の直後: IMU の最初のサンプルだけヨーが 0 で、0.2 秒後に本来の値（0.62）へ飛ぶ。機体は動いていない
  OdometryConfig config = Config();
  config.imu_settle_ns = 500'000'000;
  OdometryIntegrator odometry(config, START);
  OdometryPose pose = {};
  for (int64_t t = START; t <= START + S(2.0); t += TICK) {
    odometry.OnNeckYaw(t, 0.0);
    odometry.OnImuYaw(t, t < START + S(0.2) ? 0.0 : 0.62);
    pose = odometry.OnWheels(t, Wheels(0.0, 0.0, 0.0));
    EXPECT_NEAR(pose.yaw, 0.0, 1e-9) << "at " << (t - START) * 1e-9 << " s";
  }
  // 落ち着いたあとは、IMU の変化分を追う
  odometry.OnImuYaw(START + S(2.01), 0.92);
  pose = odometry.OnWheels(START + S(2.01), Wheels(0.0, 0.0, 0.0));
  EXPECT_NEAR(pose.yaw, 0.30, 1e-6);
}

TEST(OdometryIntegrator, WheelsAreUsedWhileImuSettles)
{
  OdometryConfig config = Config();
  config.imu_settle_ns = 500'000'000;
  OdometryIntegrator odometry(config, START);
  OdometryPose pose = {};
  for (int64_t t = START; t <= START + S(0.4); t += TICK) {
    odometry.OnNeckYaw(t, 0.0);
    odometry.OnImuYaw(t, 0.0);  // IMU は「回っていない」と言っている
    pose = odometry.OnWheels(t, Wheels(0.0, 0.0, 1.0));
  }
  EXPECT_NEAR(pose.yaw, 0.4, 0.01);  // 落ち着くまでは車輪の旋回速度で進める
}

TEST(OdometryIntegrator, GapIsNotIntegrated)
{
  OdometryIntegrator odometry(Config(), START);
  Drive(odometry, 0.5, 0.0, 0.0, 0.0, 1.0);
  const OdometryPose pose = Drive(odometry, 0.5, 0.0, 0.0, 4.0, 5.0);  // 3 秒空く
  EXPECT_NEAR(pose.x, 1.0, 0.02);  // 空いた 3 秒ぶん（1.5 m）は進まない
}

TEST(OdometryIntegrator, NanWheelIsSkipped)
{
  OdometryIntegrator odometry(Config(), START);
  OdometryPose pose = {};
  for (int64_t t = START; t <= START + S(1.0); t += TICK) {
    std::array<double, 4> w = Wheels(0.5, 0.0, 0.0);
    if (t >= START + S(0.5) && t < START + S(0.7)) {
      w[2] = std::numeric_limits<double>::quiet_NaN();
    }
    EXPECT_NO_THROW(pose = odometry.OnWheels(t, w));
    EXPECT_TRUE(std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw));
  }
  EXPECT_NEAR(pose.x, 0.4, 0.02);  // NaN だった 0.2 秒ぶん（0.1 m）は進まない
}

TEST(OdometryIntegrator, HoldsPoseWhileDead)
{
  OdometryIntegrator odometry(Config(), START);
  const OdometryPose last = Drive(odometry, 0.5, 0.0, 0.0, 0.0, 1.0);
  std::vector<OdometryPose> held;
  odometry.HoldTo(START + S(1.0), held);
  EXPECT_TRUE(held.empty());  // 車輪の速度が届いた直後は、何も足さない
  odometry.HoldTo(START + S(3.0), held);
  ASSERT_EQ(held.size(), 20u);
  for (size_t i = 0; i < held.size(); ++i) {
    EXPECT_EQ(held[i].t_ns, START + S(1.0) + static_cast<int64_t>(i + 1) * S(0.1));
    EXPECT_DOUBLE_EQ(held[i].x, last.x);
    EXPECT_DOUBLE_EQ(held[i].y, last.y);
    EXPECT_DOUBLE_EQ(held[i].yaw, last.yaw);
  }
}

TEST(OdometryIntegrator, DoesNotHoldWhileWheelsArrive)
{
  OdometryIntegrator odometry(Config(), START);
  std::vector<OdometryPose> held;
  for (int64_t t = START + TICK; t <= START + S(2.0); t += TICK) {
    odometry.HoldTo(t, held);
    odometry.OnWheels(t, Wheels(0.5, 0.0, 0.0));
  }
  EXPECT_TRUE(held.empty());
}

TEST(OdometryIntegrator, HoldsOriginBeforeFirstWheels)
{
  OdometryIntegrator odometry(Config(), START);
  std::vector<OdometryPose> held;
  odometry.HoldTo(START + S(1.0), held);
  ASSERT_EQ(held.size(), 10u);
  for (size_t i = 0; i < held.size(); ++i) {
    EXPECT_EQ(held[i].t_ns, START + static_cast<int64_t>(i + 1) * S(0.1));
    EXPECT_DOUBLE_EQ(held[i].x, 0.0);
    EXPECT_DOUBLE_EQ(held[i].y, 0.0);
    EXPECT_DOUBLE_EQ(held[i].yaw, 0.0);
  }
}

TEST(OdometryIntegrator, InvalidConfigThrows)
{
  OdometryConfig zero_wheel = Config();
  zero_wheel.wheel_d = 0.0;
  EXPECT_THROW(OdometryIntegrator(zero_wheel, START), std::invalid_argument);
  OdometryConfig negative_body = Config();
  negative_body.body_d = -0.1;
  EXPECT_THROW(OdometryIntegrator(negative_body, START), std::invalid_argument);
}

}  // namespace
