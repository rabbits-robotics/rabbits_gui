#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

#include "rabbits_gui/core/replay_index.hpp"

namespace
{

using rabbits_gui::LoadReplayIndex;
using rabbits_gui::ReplayIndex;
using rabbits_gui::SaveReplayIndex;

class ReplayIndexTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
    dir_ = std::filesystem::temp_directory_path() /
      (std::string("rabbits_gui_replay_index_") + info->name());
    std::filesystem::remove_all(dir_);
    std::filesystem::create_directories(dir_);
    path_ = (dir_ / rabbits_gui::REPLAY_INDEX_FILE).string();
  }

  void TearDown() override
  {
    std::filesystem::remove_all(dir_);
  }

  void WriteText(const std::string & text) const
  {
    std::ofstream out(path_);
    out << text;
  }

  std::string ReadText() const
  {
    std::ifstream in(path_);
    std::stringstream buffer;
    buffer << in.rdbuf();
    return buffer.str();
  }

  // 2026-12-03 の bag と同じ桁の値
  static ReplayIndex Sample()
  {
    ReplayIndex index;
    index.source_bag = "20261203-000057";
    index.start_ns = 1796307469864720539;
    index.end_ns = 1796308186953526221;
    index.dropped_ns = 83810469511543;
    index.alive = {
      {1796307696840000001, 1796307861608000002},
      {1796307900000000003, 1796307910000000004}};
    index.reboot_jumps = {1796307696840000001, 1796307900000000003};
    return index;
  }

  std::filesystem::path dir_;
  std::string path_;
};

TEST_F(ReplayIndexTest, RoundTrip)
{
  const ReplayIndex saved = Sample();
  SaveReplayIndex(saved, path_);
  const std::optional<ReplayIndex> loaded = LoadReplayIndex(path_);
  ASSERT_TRUE(loaded.has_value());
  EXPECT_EQ(loaded->bake_version, ReplayIndex::BAKE_VERSION);
  EXPECT_EQ(loaded->source_bag, "20261203-000057");
  EXPECT_EQ(loaded->start_ns, 1796307469864720539);
  EXPECT_EQ(loaded->end_ns, 1796308186953526221);
  EXPECT_EQ(loaded->dropped_ns, 83810469511543);
  ASSERT_EQ(loaded->alive.size(), 2u);
  EXPECT_EQ(loaded->alive[0].start_ns, 1796307696840000001);
  EXPECT_EQ(loaded->alive[0].end_ns, 1796307861608000002);
  EXPECT_EQ(loaded->alive[1].start_ns, 1796307900000000003);
  EXPECT_EQ(loaded->alive[1].end_ns, 1796307910000000004);
  ASSERT_EQ(loaded->reboot_jumps.size(), 2u);
  EXPECT_EQ(loaded->reboot_jumps[0], 1796307696840000001);
  EXPECT_EQ(loaded->reboot_jumps[1], 1796307900000000003);
}

TEST_F(ReplayIndexTest, EmptyListsRoundTrip)
{
  ReplayIndex saved = Sample();
  saved.alive.clear();
  saved.reboot_jumps.clear();
  SaveReplayIndex(saved, path_);
  const std::optional<ReplayIndex> loaded = LoadReplayIndex(path_);
  ASSERT_TRUE(loaded.has_value());
  EXPECT_TRUE(loaded->alive.empty());
  EXPECT_TRUE(loaded->reboot_jumps.empty());
  EXPECT_EQ(loaded->end_ns, 1796308186953526221);
}

TEST_F(ReplayIndexTest, MissingFileReturnsNullopt)
{
  std::string error;
  EXPECT_FALSE(LoadReplayIndex((dir_ / "none.yaml").string(), &error).has_value());
  EXPECT_FALSE(error.empty());
}

TEST_F(ReplayIndexTest, BrokenYamlReturnsNullopt)
{
  WriteText("alive: [1, 2");
  std::string error;
  EXPECT_FALSE(LoadReplayIndex(path_, &error).has_value());
  EXPECT_FALSE(error.empty());
}

TEST_F(ReplayIndexTest, MissingKeyReturnsNullopt)
{
  SaveReplayIndex(Sample(), path_);
  // end_ns の行だけを消す（alive の中の end_ns は 1 行にまとまっていても残す）
  std::stringstream in(ReadText());
  std::string kept;
  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind("end_ns:", 0) != 0) {
      kept += line + "\n";
    }
  }
  ASSERT_NE(kept, ReadText());
  WriteText(kept);
  std::string error;
  EXPECT_FALSE(LoadReplayIndex(path_, &error).has_value());
  EXPECT_NE(error.find("end_ns"), std::string::npos) << error;
}

TEST_F(ReplayIndexTest, EndBeforeStartReturnsNullopt)
{
  ReplayIndex index = Sample();
  index.end_ns = index.start_ns - 1;
  SaveReplayIndex(index, path_);
  std::string error;
  EXPECT_FALSE(LoadReplayIndex(path_, &error).has_value());
  EXPECT_FALSE(error.empty());
}

TEST_F(ReplayIndexTest, LoadWithoutErrorPointerDoesNotCrash)
{
  EXPECT_FALSE(LoadReplayIndex((dir_ / "none.yaml").string()).has_value());
}

TEST_F(ReplayIndexTest, SaveToUnwritablePathThrows)
{
  EXPECT_THROW(
    SaveReplayIndex(Sample(), (dir_ / "no_such_dir" / "replay_index.yaml").string()),
    std::runtime_error);
}

TEST_F(ReplayIndexTest, SavesAndLoadsParamsHash)
{
  ReplayIndex saved = Sample();
  saved.params_hash = "0123456789abcdef";
  SaveReplayIndex(saved, path_);
  const std::optional<ReplayIndex> loaded = LoadReplayIndex(path_);
  ASSERT_TRUE(loaded.has_value());
  EXPECT_EQ(loaded->params_hash, "0123456789abcdef");
}

TEST_F(ReplayIndexTest, EmptyParamsHashRoundTrips)
{
  SaveReplayIndex(Sample(), path_);
  const std::optional<ReplayIndex> loaded = LoadReplayIndex(path_);
  ASSERT_TRUE(loaded.has_value());
  EXPECT_EQ(loaded->params_hash, "");
}

TEST_F(ReplayIndexTest, MissingParamsHashIsRejected)
{
  // 前の版の索引には params_hash が無い。読めないものとして扱い、焼き込みを作り直させる
  SaveReplayIndex(Sample(), path_);
  std::stringstream in(ReadText());
  std::string kept;
  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind("params_hash:", 0) != 0) {
      kept += line + "\n";
    }
  }
  ASSERT_NE(kept, ReadText());
  WriteText(kept);
  std::string error;
  EXPECT_FALSE(LoadReplayIndex(path_, &error).has_value());
  EXPECT_NE(error.find("params_hash"), std::string::npos) << error;
}

}  // namespace
