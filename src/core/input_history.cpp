#include "rabbits_gui/core/input_history.hpp"

namespace rabbits_gui
{

void InputHistory::Add(int64_t t_ns, int dx, int dy)
{
  if (received_ && t_ns < last_ns_) {
    samples_.clear();  // 時刻が戻った
  }
  received_ = true;
  last_ns_ = t_ns;
  samples_.push_back({t_ns, dx, dy});
  while (!samples_.empty() && t_ns - samples_.front().t_ns > WINDOW_NS) {
    samples_.pop_front();
  }
}

void InputHistory::Sum(int64_t now_ns, int & dx, int & dy) const
{
  dx = 0;
  dy = 0;
  if (!received_ || now_ns < last_ns_) {
    return;
  }
  for (const Sample & sample : samples_) {
    if (now_ns - sample.t_ns <= WINDOW_NS) {
      dx += sample.dx;
      dy += sample.dy;
    }
  }
}

bool InputHistory::Stale(int64_t now_ns) const
{
  return !received_ || now_ns < last_ns_ || now_ns - last_ns_ > STALE_NS;
}

}  // namespace rabbits_gui
