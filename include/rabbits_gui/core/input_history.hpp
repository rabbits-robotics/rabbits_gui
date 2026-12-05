// InputHistory: 入力パネルのための、直近の入力の記録。
//   - マウスの移動量を、直近 WINDOW_NS ぶんだけためる（矢印に出す量）
//   - 入力が届いているか（STALE_NS 以上届いていなければ「入力なし」）
// 時刻は呼ぶ側が渡す（bag の再生では sim time）。時刻が戻ったら、ためた分を捨てる。
// 時刻が止まっている間（再生の一時停止）は、古くならない
#ifndef RABBITS_GUI__CORE__INPUT_HISTORY_HPP_
#define RABBITS_GUI__CORE__INPUT_HISTORY_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>

namespace rabbits_gui
{

class InputHistory
{
public:
  static constexpr int64_t WINDOW_NS = 100'000'000;  // 矢印に出す移動量をためる長さ
  static constexpr int64_t STALE_NS = 500'000'000;   // これより長く届かなければ「入力なし」

  // 入力を 1 つ受けた。t_ns が前回より前なら（時刻が戻った）、ためた分を捨ててから入れる
  void Add(int64_t t_ns, int dx, int dy);
  // now_ns から WINDOW_NS 以内の移動量の合計。1 度も届いていない、now_ns が最後の Add より前なら 0
  void Sum(int64_t now_ns, int & dx, int & dy) const;
  // 1 度も届いていない、STALE_NS より長く届いていない、now_ns が最後の Add より前、のどれかなら true
  bool Stale(int64_t now_ns) const;
  // ためている数（テスト用）
  size_t size() const {return samples_.size();}

private:
  struct Sample
  {
    int64_t t_ns;
    int dx;
    int dy;
  };

  std::deque<Sample> samples_;
  bool received_ = false;
  int64_t last_ns_ = 0;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__INPUT_HISTORY_HPP_
