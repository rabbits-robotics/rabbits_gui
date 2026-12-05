#include "rabbits_gui/core/playback_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace rabbits_gui
{

namespace
{

// ns → "mm:ss.s"（0.1 秒に四捨五入）
std::string FormatDuration(int64_t duration_ns)
{
  const int64_t tenths = (duration_ns + 50'000'000) / 100'000'000;
  char buffer[32];
  std::snprintf(
    buffer, sizeof(buffer), "%02lld:%02lld.%lld",
    static_cast<long long>(tenths / 600), static_cast<long long>((tenths / 10) % 60),
    static_cast<long long>(tenths % 10));
  return buffer;
}

}  // namespace

PlaybackModel::PlaybackModel(const ReplayIndex & index)
: index_(index)
{
}

int64_t PlaybackModel::Clamp(int64_t t_ns) const
{
  return std::clamp(t_ns, index_.start_ns, index_.end_ns);
}

int64_t PlaybackModel::Landing(int64_t jump_ns) const
{
  return Clamp(jump_ns - PRE_ROLL_NS);
}

int PlaybackModel::SliderFromTime(int64_t t_ns) const
{
  const int64_t length = index_.end_ns - index_.start_ns;
  if (length <= 0) {
    return 0;
  }
  // 掛け算は double で（ns × SLIDER_MAX は、長い bag だと int64 に収まらない）
  const double ratio = static_cast<double>(Clamp(t_ns) - index_.start_ns) /
    static_cast<double>(length);
  return static_cast<int>(std::lround(ratio * SLIDER_MAX));
}

int64_t PlaybackModel::TimeFromSlider(int value) const
{
  const int64_t length = index_.end_ns - index_.start_ns;
  const int clamped = std::clamp(value, 0, SLIDER_MAX);
  if (clamped == SLIDER_MAX) {
    return index_.end_ns;  // 終点は丸め誤差なしで返す
  }
  return index_.start_ns + std::llround(
    static_cast<double>(length) * clamped / static_cast<double>(SLIDER_MAX));
}

std::optional<int64_t> PlaybackModel::NextJump(int64_t now_ns) const
{
  for (const int64_t jump : index_.reboot_jumps) {
    const int64_t landing = Landing(jump);
    if (landing > now_ns + NEXT_EPS_NS) {
      return landing;
    }
  }
  return std::nullopt;
}

std::optional<int64_t> PlaybackModel::PrevJump(int64_t now_ns) const
{
  for (auto it = index_.reboot_jumps.rbegin(); it != index_.reboot_jumps.rend(); ++it) {
    const int64_t landing = Landing(*it);
    if (landing < now_ns - PREV_GRACE_NS) {
      return landing;
    }
  }
  return std::nullopt;
}

int64_t PlaybackModel::EndMarginNs(double rate) const
{
  return std::llround(END_MARGIN_S * std::max(1.0, rate) * 1e9);
}

bool PlaybackModel::TimeJumped(int64_t previous_ns, int64_t now_ns)
{
  const int64_t step_ns = now_ns - previous_ns;
  return step_ns <= -BACK_JUMP_NS || step_ns >= FORWARD_JUMP_NS;
}

bool PlaybackModel::AtEnd(int64_t now_ns, double rate) const
{
  return now_ns >= index_.end_ns - EndMarginNs(rate);
}

int64_t PlaybackModel::ClampSeek(int64_t t_ns, double rate) const
{
  const int64_t last = std::max(index_.start_ns, index_.end_ns - EndMarginNs(rate));
  return std::clamp(t_ns, index_.start_ns, last);
}

std::string PlaybackModel::FormatElapsed(int64_t t_ns) const
{
  return FormatDuration(Clamp(t_ns) - index_.start_ns);
}

std::string PlaybackModel::FormatLength() const
{
  return FormatDuration(std::max<int64_t>(0, index_.end_ns - index_.start_ns));
}

}  // namespace rabbits_gui
