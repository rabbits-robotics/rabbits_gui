// 焼き込み: 元の bag から、再生用 bag（最後の時計の飛びより後だけ）と索引（replay_index.yaml）を作る。
//   - 元の bag は読むだけ。書き込みも削除もしない
//   - メッセージは復号せずにそのまま写す（トピック名、時刻、中身、QoS、メッセージの定義を変えない）
//   - 再生用 bag がすでにあり、索引の版、元の bag の名前、パラメータのハッシュが合えば、何もしない（force で作り直す）
//   - BakeAddon を渡すと、写しながらメッセージを足せる（オドメトリの /tf など）。足す中身は core は知らない
//   - 出力先を消して作り直すのは、焼き込みが作ったものだと分かるとき（索引がある、またはフォルダ名が .replay で終わる）で、
//     中身が再生用 bag のファイル（metadata.yaml、*.mcap、replay_index.yaml）だけのとき。それ以外は何も消さずに例外
//   - 出力先が元の bag のフォルダと同じか、その中にあるときは例外
#ifndef RABBITS_GUI__CORE__REPLAY_BAKE_HPP_
#define RABBITS_GUI__CORE__REPLAY_BAKE_HPP_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "rabbits_gui/types/replay_types.hpp"

namespace rabbits_gui
{

// 末尾の / を除き、".replay" を付ける。"bag/20261203-000057/" → "bag/20261203-000057.replay"
std::string DefaultOutputUri(const std::string & bag_uri);

// 失敗は std::runtime_error（メッセージに原因）。
// cancelled は「途中でやめるか」を尋ねる関数（Ctrl-C など）。true を返したら、そこで例外を出して止まる。
//   1 回目の読みの間なら、前の再生用 bag は消さない。
//   写している途中なら、索引の無い出力が残り、次の実行で作り直す
// 焼き込みの 2 回目の読み（残す範囲を写す所）に付いて、メッセージを足す部品
class BakeAddon
{
public:
  virtual ~BakeAddon() = default;
  // 足すトピック。メッセージの定義と QoS は、元の bag に同じ型のトピックがあれば、そこから写す
  virtual std::vector<AddedTopic> Topics() const = 0;
  // 2 回目の読みの前に 1 回
  virtual void Begin(const ScanResult & scan) = 0;
  // 残すメッセージごとに、それを書く前に呼ぶ。足すメッセージ（時刻はそのメッセージ以前）を out に入れる
  virtual void OnMessage(
    const std::string & topic, int64_t t_ns, const uint8_t * data, size_t size,
    std::vector<AddedMessage> & out) = 0;
  // 最後のメッセージのあとに 1 回。end_ns は再生用 bag の終点
  virtual void End(int64_t end_ns, std::vector<AddedMessage> & out) = 0;
};

// addons は、最新のものがあって何もしないとき（UP_TO_DATE）は呼ばれない
BakeReport RunBake(
  const BakeOptions & options, const std::function<bool()> & cancelled = nullptr,
  const std::vector<BakeAddon *> & addons = {});

// パラメータ（名前, 値を文字列にしたもの）のハッシュ。並び順に依らない。FNV-1a 64 bit の 16 進 16 桁
std::string HashParams(std::vector<std::pair<std::string, std::string>> name_values);

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__REPLAY_BAKE_HPP_
