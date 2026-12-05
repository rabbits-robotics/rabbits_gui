// 画面の隅に出すテキスト（モード、HP、熱量）を組み立てる
#ifndef RABBITS_GUI__CORE__STATUS_TEXT_HPP_
#define RABBITS_GUI__CORE__STATUS_TEXT_HPP_

#include <cstdint>
#include <string>

#include "rabbits_gui/types/view_types.hpp"

namespace rabbits_gui
{

// 2 行の文字列を返す（行の区切りは "\n"）。
//   1 行目: "モード: " + 当てはまるものを " / " でつなぐ。順番は 無限回転、しゃがみ、リーン 左 / 右、低速。
//           どれも当てはまらなければ "通常"。reference.valid が false なら "モード: --"
//   2 行目: "HP 180 / 200   熱量 40 / 90"。robot.valid が false なら "HP -- / --   熱量 -- / --"
// モードは名前で引く。mode_name に無いモード、mode_value に値が無いモードは「当てはまらない」として扱う
std::string StatusText(
  const ReferenceView & reference, const RobotView & robot, const StatusRules & rules);

// 最後に受けた時刻から timeout_ns 以内か。時刻が戻っていたら（now_ns < last_ns）古いとみなす
bool IsFresh(int64_t last_ns, int64_t now_ns, int64_t timeout_ns);

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__STATUS_TEXT_HPP_
