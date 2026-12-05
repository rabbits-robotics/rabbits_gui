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
  static constexpr int BAKE_VERSION = 1;

  int bake_version = BAKE_VERSION;    // 焼き込みの版。作り直しが要るかの判定に使う
  std::string source_bag;             // 元の bag のフォルダ名だけ（パスは入れない）
  int64_t start_ns = 0;               // 再生用 bag の始点
  int64_t end_ns = 0;                 // 再生用 bag の終点
  int64_t dropped_ns = 0;             // 元の bag の先頭から切り落とした長さ
  std::vector<Span> alive;            // 機体が生きていた区間
  std::vector<int64_t> reboot_jumps;  // 復電のジャンプ先
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__TYPES__REPLAY_TYPES_HPP_
