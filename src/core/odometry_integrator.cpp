#include "rabbits_gui/core/odometry_integrator.hpp"

#include <cmath>
#include <stdexcept>

namespace rabbits_gui
{

namespace
{

// −π〜π に畳む
double Wrap(double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}

const OdometryConfig & Checked(const OdometryConfig & config)
{
  if (!(config.wheel_d > 0.0) || !(config.body_d > 0.0)) {
    throw std::invalid_argument("OdometryConfig: wheel_d and body_d must be positive");
  }
  return config;
}

}  // namespace

OdometryIntegrator::OdometryIntegrator(const OdometryConfig & config, int64_t start_ns)
: config_(Checked(config)),
  omni_(config.wheel_d, config.body_d),
  last_output_ns_(start_ns)
{
}

OdometryPose OdometryIntegrator::OnWheels(int64_t t_ns, const std::array<double, 4> & velocity)
{
  double dt = 0.0;
  if (has_wheels_) {
    const int64_t step_ns = t_ns - last_wheels_ns_;
    if (step_ns > 0 && step_ns <= config_.max_step_ns) {
      dt = static_cast<double>(step_ns) * 1e-9;
    }
  }
  has_wheels_ = true;
  last_wheels_ns_ = t_ns;  // 速度が無効でも時刻は進める（無効だった間を、あとでまとめて積分しない）

  bool valid = true;
  for (const double v : velocity) {
    valid = valid && std::isfinite(v);
  }
  if (valid) {
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
    const double offset = config_.wheel_velocity_offset;
    omni_.CalcBodyVel(
      config_.wheel_sign * (velocity[0] + offset), config_.wheel_sign * (velocity[1] + offset),
      config_.wheel_sign * (velocity[2] + offset), config_.wheel_sign * (velocity[3] + offset),
      vx, vy, wz);
    wz *= config_.rot_sign;

    yaw_ = Wrap(yaw_ + wz * dt);
    x_ += (vx * std::cos(yaw_) - vy * std::sin(yaw_)) * dt;
    y_ += (vx * std::sin(yaw_) + vy * std::cos(yaw_)) * dt;
  }

  last_output_ns_ = t_ns;
  return {t_ns, x_, y_, yaw_};
}

void OdometryIntegrator::HoldTo(int64_t t_ns, std::vector<OdometryPose> & out)
{
  if (config_.hold_period_ns <= 0) {
    return;
  }
  while (last_output_ns_ + config_.hold_period_ns <= t_ns) {
    last_output_ns_ += config_.hold_period_ns;
    out.push_back({last_output_ns_, x_, y_, yaw_});
  }
}

}  // namespace rabbits_gui
