#include "rabbits_gui/core/peak_hold.hpp"

#include <stdexcept>

namespace rabbits_gui
{

PeakHold::PeakHold(int64_t hold_ns)
: hold_ns_(hold_ns)
{
  if (hold_ns < 0) {
    throw std::invalid_argument("hold_ns must be 0 or more");
  }
}

float PeakHold::Add(int64_t t_ns, float value)
{
  if (!samples_.empty() && t_ns < samples_.back().t_ns) {
    samples_.clear();  // 時刻が戻った
  }
  while (!samples_.empty() && samples_.back().value <= value) {
    samples_.pop_back();
  }
  samples_.push_back({t_ns, value});
  while (t_ns - samples_.front().t_ns > hold_ns_) {
    samples_.pop_front();
  }
  return samples_.front().value;
}

}  // namespace rabbits_gui
