// bag の再生まわりで受け渡すデータの型。処理は持たない
#ifndef RABBITS_GUI__TYPES__REPLAY_TYPES_HPP_
#define RABBITS_GUI__TYPES__REPLAY_TYPES_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace rabbits_gui
{

// 時刻の区間 [ns]
struct Span
{
  int64_t start_ns;
  int64_t end_ns;
};

// BagScanner に渡すメッセージの種類
enum class MessageKind
{
  ALIVE,   // 機体が生きている間だけ出るもの（joint_states）
  REBOOT,  // ファームウェアの再起動（firmware_reboot）
  OTHER,
};

struct ScanConfig
{
  int64_t clock_jump_ns = 60'000'000'000;    // これを超える間隔は時計の飛び
  int64_t alive_gap_ns = 500'000'000;        // ALIVE の間隔がこれ以内なら同じ区間
  int64_t reboot_attach_ns = 3'000'000'000;  // 区間の始点からこれ以内の REBOOT は始点に付ける
};

struct ScanResult
{
  bool empty = true;                  // Add が 1 回も呼ばれていない
  int64_t first_ns = 0;               // 最初のメッセージ（飛びより前を含む）
  int64_t start_ns = 0;               // 残す範囲の始点 = 最後の飛びの直後のメッセージ
  int64_t end_ns = 0;                 // 最後のメッセージ
  std::vector<Span> alive;            // start_ns 以降の、ALIVE が続いた区間
  std::vector<int64_t> reboot_jumps;  // 復電のジャンプ先。昇順、重複なし
};

// 再生用 bag の索引（再生用 bag のフォルダの replay_index.yaml）。YAML のキーはメンバ名と同じ
struct ReplayIndex
{
  // 焼き込みの版。再生用 bag の中身が変わる変更（足すトピック、オドメトリの計算の決まりや既定値）をしたら上げる。
  // 上げると、前に作った再生用 bag は次の実行で作り直される。パラメータの変更は params_hash が拾うので、上げなくてよい。
  //   2: 焼き込みで足すトピック（/tf）が入った
  //   3: 向きを車輪だけから出す（IMU は使わない）。オドメトリなしでも、原点に固定の /tf を足す
  static constexpr int BAKE_VERSION = 3;

  int bake_version = BAKE_VERSION;    // 焼き込みの版。作り直しが要るかの判定に使う
  std::string source_bag;             // 元の bag のフォルダ名だけ（パスは入れない）
  int64_t start_ns = 0;               // 再生用 bag の始点
  int64_t end_ns = 0;                 // 再生用 bag の終点
  int64_t dropped_ns = 0;             // 元の bag の先頭から切り落とした長さ
  std::vector<Span> alive;            // 機体が生きていた区間
  std::vector<int64_t> reboot_jumps;  // 復電のジャンプ先
  std::string params_hash;            // 焼き込みに使ったパラメータのハッシュ（16 進）。変わっていたら作り直す
};

// 焼き込みで足すトピック
struct AddedTopic
{
  std::string name;  // 例: /tf
  std::string type;  // 例: tf2_msgs/msg/TFMessage
};

// 焼き込みで足すメッセージ（CDR にしたもの）
struct AddedMessage
{
  std::string topic;
  int64_t t_ns;  // 受信時刻として書く
  std::vector<uint8_t> cdr;
};

// 焼き込み（RunBake）の入力
struct BakeOptions
{
  std::string bag_uri;                             // 元の bag のフォルダ。読むだけ
  std::string output_uri;                          // 再生用 bag のフォルダ。空なら <元の bag>.replay
  bool force = false;                              // 再生用 bag が最新でも作り直す
  ScanConfig scan;
  std::string alive_topic = "/joint_states";       // MessageKind::ALIVE にするトピック
  std::string reboot_topic = "/firmware_reboot";   // MessageKind::REBOOT にするトピック
  std::string params_hash;                         // 索引に書く。前の索引と違えば、最新とみなさずに作り直す
};

enum class BakeStatus
{
  BAKED,       // 再生用 bag を作った（作り直した）
  UP_TO_DATE,  // 最新のものがあったので何もしなかった
};

struct BakeReport
{
  BakeStatus status = BakeStatus::BAKED;
  std::string output_uri;
  ReplayIndex index;
  uint64_t messages_written = 0;  // 足した分を含む。UP_TO_DATE のときは 0
  uint64_t messages_added = 0;    // BakeAddon が足した分
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__TYPES__REPLAY_TYPES_HPP_
