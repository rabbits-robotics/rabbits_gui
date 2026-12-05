// BagScanner: bag のメッセージの時刻を頭から順に受けて、再生に使う範囲を決める。メッセージの中身は見ない。
//   - 時計の飛び（隣り合うメッセージの間隔が clock_jump_ns を超える所）のうち、最後のものより後だけを残す
//   - 機体が生きていた区間（ALIVE のメッセージが alive_gap_ns 以内の間隔で続いた区間）
//   - 復電のジャンプ先（REBOOT のメッセージごとに 1 つ。区間の頭に出た REBOOT は、区間の始点に付ける）
#ifndef RABBITS_GUI__CORE__BAG_SCANNER_HPP_
#define RABBITS_GUI__CORE__BAG_SCANNER_HPP_

#include <cstdint>
#include <vector>

#include "rabbits_gui/types/replay_types.hpp"

namespace rabbits_gui
{

class BagScanner
{
public:
  explicit BagScanner(const ScanConfig & config = ScanConfig());

  // 時刻の昇順で呼ぶ
  void Add(int64_t t_ns, MessageKind kind);
  ScanResult Finish() const;

private:
  ScanConfig config_;
  bool empty_ = true;
  int64_t first_ns_ = 0;
  int64_t start_ns_ = 0;
  int64_t last_ns_ = 0;
  std::vector<Span> alive_;
  std::vector<int64_t> reboots_;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__BAG_SCANNER_HPP_
