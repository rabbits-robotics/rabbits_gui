#include "rabbits_gui/core/bag_scanner.hpp"

#include <algorithm>

namespace rabbits_gui
{

BagScanner::BagScanner(const ScanConfig & config)
: config_(config)
{
}

void BagScanner::Add(int64_t t_ns, MessageKind kind)
{
  if (empty_) {
    empty_ = false;
    first_ns_ = t_ns;
    start_ns_ = t_ns;
  } else if (t_ns - last_ns_ > config_.clock_jump_ns) {
    // 時計の飛び: ここより前は捨てる
    start_ns_ = t_ns;
    alive_.clear();
    reboots_.clear();
  }
  last_ns_ = t_ns;

  if (kind == MessageKind::ALIVE) {
    if (alive_.empty() || t_ns - alive_.back().end_ns > config_.alive_gap_ns) {
      alive_.push_back({t_ns, t_ns});
    } else {
      alive_.back().end_ns = t_ns;
    }
  } else if (kind == MessageKind::REBOOT) {
    reboots_.push_back(t_ns);
  }
}

ScanResult BagScanner::Finish() const
{
  ScanResult result;
  result.empty = empty_;
  result.first_ns = first_ns_;
  result.start_ns = start_ns_;
  result.end_ns = last_ns_;
  result.alive = alive_;
  for (const int64_t reboot : reboots_) {
    int64_t jump = reboot;
    for (const Span & span : alive_) {
      if (span.start_ns <= reboot && reboot <= span.end_ns) {
        if (reboot - span.start_ns <= config_.reboot_attach_ns) {
          jump = span.start_ns;
        }
        break;
      }
    }
    result.reboot_jumps.push_back(jump);
  }
  std::sort(result.reboot_jumps.begin(), result.reboot_jumps.end());
  result.reboot_jumps.erase(
    std::unique(result.reboot_jumps.begin(), result.reboot_jumps.end()),
    result.reboot_jumps.end());
  return result;
}

}  // namespace rabbits_gui
