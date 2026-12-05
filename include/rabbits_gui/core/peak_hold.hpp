// PeakHold: 直近の一定時間（保持時間）の最大値。グラフ（rviz の Plotter2D）に短い山を取りこぼさせないために使う。
// Plotter2D は画面を 1 回描くごとに最新の値を 1 つしか取り込まないので、描く間隔より短い山は、
// そのままだと写らないことがある。山を保持時間のあいだ出し続ければ、必ず 1 回は取り込まれる。
// 時刻は呼ぶ側が渡す（画面を描く間隔に合わせるので、bag の時刻ではなく実時間）
#ifndef RABBITS_GUI__CORE__PEAK_HOLD_HPP_
#define RABBITS_GUI__CORE__PEAK_HOLD_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>

namespace rabbits_gui
{

class PeakHold
{
public:
  // hold_ns: 保持時間。0 なら入れた値をそのまま返す。負なら std::invalid_argument
  explicit PeakHold(int64_t hold_ns);

  // 値を 1 つ入れ、t_ns から hold_ns 以内に入れた値（いま入れた値を含む）の最大値を返す。
  // t_ns が前回より前なら（時刻が戻った）、覚えている分を捨ててから入れる
  float Add(int64_t t_ns, float value);
  // 覚えている数（テスト用）
  size_t size() const {return samples_.size();}

private:
  struct Sample
  {
    int64_t t_ns;
    float value;
  };

  int64_t hold_ns_;
  // 古い順。値は前から後ろへ小さくなる（あとから入った値以下のものは、最大値になれないので捨てる）
  std::deque<Sample> samples_;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__PEAK_HOLD_HPP_
