// 焼き込み: 元の bag から、再生用 bag（最後の時計の飛びより後だけ）と索引（replay_index.yaml）を作る。
//   - 元の bag は読むだけ。書き込みも削除もしない
//   - メッセージは復号せずにそのまま写す（トピック名、時刻、中身、QoS、メッセージの定義を変えない）
//   - 再生用 bag がすでにあり、索引の版と元の bag の名前が合えば、何もしない（force で作り直す）
//   - 出力先を消して作り直すのは、焼き込みが作ったものだと分かるとき（索引がある、またはフォルダ名が .replay で終わる）で、
//     中身が再生用 bag のファイル（metadata.yaml、*.mcap、replay_index.yaml）だけのとき。それ以外は何も消さずに例外
//   - 出力先が元の bag のフォルダと同じか、その中にあるときは例外
#ifndef RABBITS_GUI__CORE__REPLAY_BAKE_HPP_
#define RABBITS_GUI__CORE__REPLAY_BAKE_HPP_

#include <functional>
#include <string>

#include "rabbits_gui/types/replay_types.hpp"

namespace rabbits_gui
{

// 末尾の / を除き、".replay" を付ける。"bag/20261203-000057/" → "bag/20261203-000057.replay"
std::string DefaultOutputUri(const std::string & bag_uri);

// 失敗は std::runtime_error（メッセージに原因）。
// cancelled は「途中でやめるか」を尋ねる関数（Ctrl-C など）。true を返したら、そこで例外を出して止まる。
//   1 回目の読みの間なら、前の再生用 bag は消さない。
//   写している途中なら、索引の無い出力が残り、次の実行で作り直す
BakeReport RunBake(
  const BakeOptions & options, const std::function<bool()> & cancelled = nullptr);

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__REPLAY_BAKE_HPP_
