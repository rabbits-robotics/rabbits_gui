// 焼き込み: 元の bag から、再生用 bag（最後の時計の飛びより後だけ）と索引（replay_index.yaml）を作る。
//   - 元の bag は読むだけ。書き込みも削除もしない
//   - メッセージは復号せずにそのまま写す（トピック名、時刻、中身、QoS、メッセージの定義を変えない）
//   - 再生用 bag がすでにあり、索引の版と元の bag の名前が合えば、何もしない（force で作り直す）
//   - 出力先に再生用 bag のファイル（metadata.yaml、*.mcap、replay_index.yaml）以外があれば、何も消さずに例外
#ifndef RABBITS_GUI__CORE__REPLAY_BAKE_HPP_
#define RABBITS_GUI__CORE__REPLAY_BAKE_HPP_

#include <string>

#include "rabbits_gui/types/replay_types.hpp"

namespace rabbits_gui
{

// 末尾の / を除き、".replay" を付ける。"bag/20261203-000057/" → "bag/20261203-000057.replay"
std::string DefaultOutputUri(const std::string & bag_uri);

// 失敗は std::runtime_error（メッセージに原因）
BakeReport RunBake(const BakeOptions & options);

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__REPLAY_BAKE_HPP_
