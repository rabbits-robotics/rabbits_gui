// 再生用 bag の索引（ReplayIndex）を YAML で読み書きする
#ifndef RABBITS_GUI__CORE__REPLAY_INDEX_HPP_
#define RABBITS_GUI__CORE__REPLAY_INDEX_HPP_

#include <optional>
#include <string>

#include "rabbits_gui/types/replay_types.hpp"

namespace rabbits_gui
{

constexpr const char * REPLAY_INDEX_FILE = "replay_index.yaml";

// 書けなければ std::runtime_error
void SaveReplayIndex(const ReplayIndex & index, const std::string & path);

// 読めない、キーが足りない、型が違う、end_ns < start_ns のときは nullopt。error があれば理由を入れる
std::optional<ReplayIndex> LoadReplayIndex(const std::string & path, std::string * error = nullptr);

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__REPLAY_INDEX_HPP_
