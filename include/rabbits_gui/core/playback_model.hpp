// PlaybackModel: 再生パネルの判断。索引（ReplayIndex）だけから決まり、ROS にも Qt にも触れない。
//   - 時刻 ↔ スライダーの位置
//   - 前 / 次の復電へ飛ぶときの着地の時刻（復電のジャンプ先の PRE_ROLL_NS 手前）
//   - 終点の手前で止めるかどうか
//   - 時刻の表示
//   - 再生が飛んだかどうか
#ifndef RABBITS_GUI__CORE__PLAYBACK_MODEL_HPP_
#define RABBITS_GUI__CORE__PLAYBACK_MODEL_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rabbits_gui/types/replay_types.hpp"

namespace rabbits_gui
{

class PlaybackModel
{
public:
  static constexpr int SLIDER_MAX = 10000;
  static constexpr int64_t PRE_ROLL_NS = 1'000'000'000;    // 復電のジャンプ先の 1 秒前へ飛ぶ
  static constexpr int64_t PREV_GRACE_NS = 2'000'000'000;  // 着地から 2 秒以内の「前へ」は、もう 1 つ前へ
  static constexpr int64_t NEXT_EPS_NS = 200'000'000;      // 着地がこれ以上先でなければ「次」としない
  static constexpr double END_MARGIN_S = 0.3;              // 終点のこの手前（速度が 1 より速ければ × 速度）で止める
  static constexpr int64_t BACK_JUMP_NS = 500'000'000;       // 時刻がこれ以上戻ったら「飛んだ」
  static constexpr int64_t FORWARD_JUMP_NS = 2'000'000'000;  // パネルの 1 周期でこれ以上進んだら「飛んだ」

  explicit PlaybackModel(const ReplayIndex & index);

  int64_t start_ns() const {return index_.start_ns;}
  int64_t end_ns() const {return index_.end_ns;}

  // 範囲外は 0 / SLIDER_MAX に丸める。長さ 0 の索引では常に 0
  int SliderFromTime(int64_t t_ns) const;
  // 0 → start_ns、SLIDER_MAX → end_ns。範囲外の値は丸める
  int64_t TimeFromSlider(int value) const;

  // 着地の時刻 = max(start_ns, ジャンプ先 − PRE_ROLL_NS)。無ければ nullopt
  std::optional<int64_t> NextJump(int64_t now_ns) const;  // 着地が now + NEXT_EPS_NS より後の、最初のもの
  std::optional<int64_t> PrevJump(int64_t now_ns) const;  // 着地が now − PREV_GRACE_NS より前の、最後のもの

  // 続けて読んだ 2 つの時刻の間で、再生が飛んだか（シーク、ループで頭に戻る）。
  // 飛んだら、時刻でためている表示（軌跡の線）を消す
  static bool TimeJumped(int64_t previous_ns, int64_t now_ns);

  // now >= end_ns − END_MARGIN_S × max(1, rate) 秒
  bool AtEnd(int64_t now_ns, double rate) const;

  // シークの飛び先を、始点から「終点の手前で自動停止が掛かる位置」までに収める。
  // プレーヤーは --loop で動くので、終点へそのまま飛ぶと頭へ戻ってしまう
  int64_t ClampSeek(int64_t t_ns, double rate) const;

  // 始点からの経過 "mm:ss.s"。範囲外は丸める
  std::string FormatElapsed(int64_t t_ns) const;
  // 全体の長さ。同じ書式
  std::string FormatLength() const;

  const std::vector<Span> & alive() const {return index_.alive;}
  // スライダーの上に印を描く時刻（復電のジャンプ先そのもの）
  const std::vector<int64_t> & jump_marks() const {return index_.reboot_jumps;}

private:
  int64_t Clamp(int64_t t_ns) const;
  int64_t Landing(int64_t jump_ns) const;
  int64_t EndMarginNs(double rate) const;

  ReplayIndex index_;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__PLAYBACK_MODEL_HPP_
