#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rcutils/allocator.h>
#include <rcutils/types/uint8_array.h>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/message_definition.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>

#include "rabbits_gui/core/replay_bake.hpp"
#include "rabbits_gui/core/replay_index.hpp"

namespace
{

using rabbits_gui::BakeOptions;
using rabbits_gui::BakeReport;
using rabbits_gui::BakeStatus;
using rabbits_gui::RunBake;

// 秒 → ns
int64_t S(double seconds)
{
  return std::llround(seconds * 1e9);
}

struct Msg
{
  std::string topic;
  int64_t t_ns;
};

struct Read
{
  std::string topic;
  int64_t t_ns;
  uint64_t payload;
};

const char * TypeOf(const std::string & topic)
{
  // 中身は復号しないので、型は何でもよい。/text だけ、定義の本文が空でない型にする
  return topic == "/text" ? "std_msgs/msg/String" : "std_msgs/msg/Empty";
}

// msgs を時刻順に書く。中身は「何番目に書いたか」の 8 バイト。split_every > 0 なら、その数ごとにファイルを分ける
void MakeBag(const std::filesystem::path & dir, std::vector<Msg> msgs, size_t split_every = 0)
{
  std::stable_sort(
    msgs.begin(), msgs.end(), [](const Msg & a, const Msg & b) {return a.t_ns < b.t_ns;});
  rosbag2_cpp::Writer writer;
  rosbag2_storage::StorageOptions storage;
  storage.uri = dir.string();
  storage.storage_id = "mcap";
  writer.open(storage);
  std::set<std::string> topics;
  for (const Msg & m : msgs) {
    if (topics.insert(m.topic).second) {
      rosbag2_storage::TopicMetadata meta;
      meta.name = m.topic;
      meta.type = TypeOf(m.topic);
      meta.serialization_format = "cdr";
      writer.create_topic(meta);
    }
  }
  const rcutils_allocator_t allocator = rcutils_get_default_allocator();
  for (size_t i = 0; i < msgs.size(); ++i) {
    if (split_every > 0 && i > 0 && i % split_every == 0) {
      writer.split_bagfile();
    }
    auto data = std::shared_ptr<rcutils_uint8_array_t>(
      new rcutils_uint8_array_t(rcutils_get_zero_initialized_uint8_array()),
      [](rcutils_uint8_array_t * array) {
        const rcutils_ret_t ret = rcutils_uint8_array_fini(array);
        static_cast<void>(ret);
        delete array;
      });
    ASSERT_EQ(rcutils_uint8_array_init(data.get(), sizeof(uint64_t), &allocator), RCUTILS_RET_OK);
    const uint64_t payload = i;
    std::memcpy(data->buffer, &payload, sizeof(payload));
    data->buffer_length = sizeof(payload);
    auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
    message->serialized_data = data;
    message->recv_timestamp = msgs[i].t_ns;
    message->send_timestamp = msgs[i].t_ns;
    message->topic_name = msgs[i].topic;
    writer.write(message);
  }
}

std::vector<Read> ReadBag(const std::filesystem::path & dir)
{
  rosbag2_cpp::Reader reader;
  reader.open(dir.string());
  std::vector<Read> out;
  while (reader.has_next()) {
    const auto message = reader.read_next();
    uint64_t payload = 0;
    if (message->serialized_data->buffer_length == sizeof(payload)) {
      std::memcpy(&payload, message->serialized_data->buffer, sizeof(payload));
    }
    out.push_back({message->topic_name, message->recv_timestamp, payload});
  }
  return out;
}

std::vector<rosbag2_storage::MessageDefinition> Definitions(const std::filesystem::path & dir)
{
  rosbag2_cpp::Reader reader;
  reader.open(dir.string());
  std::vector<rosbag2_storage::MessageDefinition> definitions;
  reader.get_all_message_definitions(definitions);
  return definitions;
}

// フォルダの中身の「名前 → (大きさ, 更新時刻)」
using FolderSnapshot =
  std::map<std::string, std::pair<uintmax_t, std::filesystem::file_time_type>>;

FolderSnapshot Snapshot(const std::filesystem::path & dir)
{
  FolderSnapshot out;
  for (const auto & entry : std::filesystem::directory_iterator(dir)) {
    out[entry.path().filename().string()] = {
      std::filesystem::file_size(entry), std::filesystem::last_write_time(entry)};
  }
  return out;
}

// 0〜2 秒に /x を 3 つ、100 秒の飛び、102〜104 秒に /x を 3 つ
std::vector<Msg> TwoBursts()
{
  return {{"/x", S(0)}, {"/x", S(1)}, {"/x", S(2)}, {"/x", S(102)}, {"/x", S(103)}, {"/x", S(104)}};
}

class ReplayBakeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
    root_ = std::filesystem::temp_directory_path() /
      (std::string("rabbits_gui_replay_bake_") + info->name());
    std::filesystem::remove_all(root_);
    std::filesystem::create_directories(root_);
    bag_ = root_ / "20261203-000057";
    out_ = root_ / "20261203-000057.replay";
  }

  void TearDown() override
  {
    std::filesystem::remove_all(root_);
  }

  BakeOptions Options() const
  {
    BakeOptions options;
    options.bag_uri = bag_.string();
    return options;
  }

  std::filesystem::path root_;
  std::filesystem::path bag_;
  std::filesystem::path out_;
};

TEST(DefaultOutputUriTest, StripsTrailingSlash)
{
  EXPECT_EQ(rabbits_gui::DefaultOutputUri("a/b/"), "a/b.replay");
  EXPECT_EQ(rabbits_gui::DefaultOutputUri("a/b"), "a/b.replay");
}

TEST_F(ReplayBakeTest, CopiesOnlyAfterLastJump)
{
  MakeBag(bag_, TwoBursts());
  const BakeReport report = RunBake(Options());
  EXPECT_EQ(report.status, BakeStatus::BAKED);
  EXPECT_EQ(report.output_uri, out_.string());
  EXPECT_EQ(report.messages_written, 3u);
  const std::vector<Read> read = ReadBag(out_);
  ASSERT_EQ(read.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(read[i].topic, "/x");
    EXPECT_EQ(read[i].t_ns, S(102 + static_cast<double>(i)));
    EXPECT_EQ(read[i].payload, 3u + i);  // 元の bag の 4〜6 番目の中身そのまま
  }
}

TEST_F(ReplayBakeTest, WritesIndex)
{
  std::vector<Msg> msgs = {{"/x", S(0)}, {"/x", S(1)}, {"/x", S(100)}, {"/x", S(104)}};
  for (int i = 0; i <= 200; ++i) {
    msgs.push_back({"/joint_states", S(101.0 + 0.01 * i)});
  }
  msgs.push_back({"/firmware_reboot", S(101.98)});
  MakeBag(bag_, msgs);
  const BakeReport report = RunBake(Options());
  const std::optional<rabbits_gui::ReplayIndex> index =
    rabbits_gui::LoadReplayIndex((out_ / rabbits_gui::REPLAY_INDEX_FILE).string());
  ASSERT_TRUE(index.has_value());
  EXPECT_EQ(index->bake_version, rabbits_gui::ReplayIndex::BAKE_VERSION);
  EXPECT_EQ(index->source_bag, "20261203-000057");
  EXPECT_EQ(index->start_ns, S(100));
  EXPECT_EQ(index->end_ns, S(104));
  EXPECT_EQ(index->dropped_ns, S(100));
  ASSERT_EQ(index->alive.size(), 1u);
  EXPECT_EQ(index->alive[0].start_ns, S(101));
  EXPECT_EQ(index->alive[0].end_ns, S(103));
  ASSERT_EQ(index->reboot_jumps.size(), 1u);
  EXPECT_EQ(index->reboot_jumps[0], S(101));
  // 戻り値の索引も同じ
  EXPECT_EQ(report.index.start_ns, index->start_ns);
  EXPECT_EQ(report.index.alive.size(), 1u);
}

TEST_F(ReplayBakeTest, NoAliveTopicStillBakes)
{
  MakeBag(bag_, TwoBursts());
  const BakeReport report = RunBake(Options());
  EXPECT_TRUE(report.index.alive.empty());
  EXPECT_TRUE(report.index.reboot_jumps.empty());
  EXPECT_TRUE(std::filesystem::exists(out_ / rabbits_gui::REPLAY_INDEX_FILE));
}

TEST_F(ReplayBakeTest, SecondRunIsUpToDate)
{
  MakeBag(bag_, TwoBursts());
  RunBake(Options());
  const auto before = Snapshot(out_);
  const BakeReport second = RunBake(Options());
  EXPECT_EQ(second.status, BakeStatus::UP_TO_DATE);
  EXPECT_EQ(second.index.start_ns, S(102));
  EXPECT_EQ(Snapshot(out_), before);
}

TEST_F(ReplayBakeTest, ForceRebakes)
{
  MakeBag(bag_, TwoBursts());
  RunBake(Options());
  BakeOptions options = Options();
  options.force = true;
  const BakeReport second = RunBake(options);
  EXPECT_EQ(second.status, BakeStatus::BAKED);
  EXPECT_EQ(ReadBag(out_).size(), 3u);
}

TEST_F(ReplayBakeTest, IncompleteOutputIsRebuilt)
{
  MakeBag(bag_, TwoBursts());
  // 途中で止めた焼き込みの残り: mcap と metadata.yaml はあるが索引が無い
  std::filesystem::create_directories(out_);
  std::ofstream(out_ / "metadata.yaml") << "broken";
  std::ofstream(out_ / "20261203-000057.replay_0.mcap") << "";
  const BakeReport report = RunBake(Options());
  EXPECT_EQ(report.status, BakeStatus::BAKED);
  EXPECT_EQ(ReadBag(out_).size(), 3u);
}

TEST_F(ReplayBakeTest, ForeignFileInOutputIsRefused)
{
  MakeBag(bag_, TwoBursts());
  std::filesystem::create_directories(out_);
  std::ofstream(out_ / "notes.txt") << "keep me";
  try {
    RunBake(Options());
    FAIL() << "expected std::runtime_error";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("notes.txt"), std::string::npos) << e.what();
  }
  EXPECT_TRUE(std::filesystem::exists(out_ / "notes.txt"));
}

TEST_F(ReplayBakeTest, ForeignFolderInOutputIsRefused)
{
  MakeBag(bag_, TwoBursts());
  std::filesystem::create_directories(out_ / "sub.mcap");  // 名前が mcap でも、フォルダなら消さない
  EXPECT_THROW(RunBake(Options()), std::runtime_error);
  EXPECT_TRUE(std::filesystem::exists(out_ / "sub.mcap"));
}

TEST_F(ReplayBakeTest, SourceBagIsUntouched)
{
  MakeBag(bag_, TwoBursts());
  const auto before = Snapshot(bag_);
  RunBake(Options());
  EXPECT_EQ(Snapshot(bag_), before);
}

TEST_F(ReplayBakeTest, ReadsSplitBag)
{
  std::vector<Msg> msgs;
  for (int i = 0; i < 300; ++i) {
    msgs.push_back({"/x", S(0.01 * i)});
  }
  MakeBag(bag_, msgs, 100);
  size_t files = 0;
  for (const auto & entry : std::filesystem::directory_iterator(bag_)) {
    files += entry.path().extension() == ".mcap" ? 1 : 0;
  }
  ASSERT_GE(files, 3u);
  const BakeReport report = RunBake(Options());
  EXPECT_EQ(report.messages_written, 300u);
  const std::vector<Read> read = ReadBag(out_);
  ASSERT_EQ(read.size(), 300u);
  EXPECT_EQ(read.front().payload, 0u);
  EXPECT_EQ(read.back().payload, 299u);
}

TEST_F(ReplayBakeTest, KeepsMessageDefinitions)
{
  MakeBag(bag_, {{"/x", S(0)}, {"/text", S(1)}, {"/x", S(2)}});
  RunBake(Options());
  const auto source = Definitions(bag_);
  const auto baked = Definitions(out_);
  ASSERT_EQ(baked.size(), source.size());
  bool found_text = false;
  for (const auto & definition : source) {
    const auto same = std::find(baked.begin(), baked.end(), definition);
    EXPECT_NE(same, baked.end()) << definition.topic_type;
    if (definition.topic_type == "std_msgs/msg/String") {
      found_text = true;
      EXPECT_FALSE(definition.encoded_message_definition.empty());
    }
  }
  EXPECT_TRUE(found_text);
}

TEST_F(ReplayBakeTest, ExplicitOutputUriIsUsed)
{
  MakeBag(bag_, TwoBursts());
  BakeOptions options = Options();
  options.output_uri = (root_ / "elsewhere").string();
  const BakeReport report = RunBake(options);
  EXPECT_EQ(report.output_uri, (root_ / "elsewhere").string());
  EXPECT_EQ(ReadBag(root_ / "elsewhere").size(), 3u);
  EXPECT_FALSE(std::filesystem::exists(out_));
}

TEST_F(ReplayBakeTest, MissingBagThrows)
{
  EXPECT_THROW(RunBake(Options()), std::runtime_error);
  EXPECT_FALSE(std::filesystem::exists(out_));
}

TEST_F(ReplayBakeTest, EmptyBagThrows)
{
  MakeBag(bag_, {});
  EXPECT_THROW(RunBake(Options()), std::runtime_error);
  EXPECT_FALSE(std::filesystem::exists(out_));
}

TEST_F(ReplayBakeTest, OutputSameAsInputThrows)
{
  MakeBag(bag_, TwoBursts());
  const auto before = Snapshot(bag_);
  BakeOptions options = Options();
  options.output_uri = (bag_ / ".").string();  // 書き方が違っても同じ場所
  EXPECT_THROW(RunBake(options), std::runtime_error);
  EXPECT_EQ(Snapshot(bag_), before);
}

TEST_F(ReplayBakeTest, OutputInsideSourceBagIsRefused)
{
  MakeBag(bag_, TwoBursts());
  const auto before = Snapshot(bag_);
  BakeOptions options = Options();
  options.output_uri = (bag_ / "replay").string();  // 元の bag のフォルダの中には書かない
  EXPECT_THROW(RunBake(options), std::runtime_error);
  EXPECT_EQ(Snapshot(bag_), before);
}

// 出力先に、別の記録した bag のフォルダを間違えて渡した。中身は metadata.yaml と mcap だけなので、
// ファイルの種類だけを見ると再生用 bag と区別が付かない
TEST_F(ReplayBakeTest, RecordedBagAsOutputIsRefused)
{
  MakeBag(bag_, TwoBursts());
  const std::filesystem::path other = root_ / "20261201-001923";
  MakeBag(other, TwoBursts());
  const auto before = Snapshot(other);
  BakeOptions options = Options();
  options.output_uri = other.string();
  EXPECT_THROW(RunBake(options), std::runtime_error);
  EXPECT_EQ(Snapshot(other), before);
  options.force = true;  // force でも消さない
  EXPECT_THROW(RunBake(options), std::runtime_error);
  EXPECT_EQ(Snapshot(other), before);
}

TEST_F(ReplayBakeTest, IncompleteOutputWithOtherNameIsRefused)
{
  MakeBag(bag_, TwoBursts());
  const std::filesystem::path elsewhere = root_ / "elsewhere";
  std::filesystem::create_directories(elsewhere);
  std::ofstream(elsewhere / "metadata.yaml") << "broken";
  std::ofstream(elsewhere / "elsewhere_0.mcap") << "";
  const auto before = Snapshot(elsewhere);
  BakeOptions options = Options();
  options.output_uri = elsewhere.string();
  EXPECT_THROW(RunBake(options), std::runtime_error);
  EXPECT_EQ(Snapshot(elsewhere), before);
}

TEST_F(ReplayBakeTest, ReplayAtExplicitOutputIsRebuiltWithForce)
{
  MakeBag(bag_, TwoBursts());
  BakeOptions options = Options();
  options.output_uri = (root_ / "elsewhere").string();
  RunBake(options);
  options.force = true;  // 索引があるので、焼き込みが作ったものだと分かる
  const BakeReport second = RunBake(options);
  EXPECT_EQ(second.status, BakeStatus::BAKED);
  EXPECT_EQ(ReadBag(root_ / "elsewhere").size(), 3u);
}

TEST_F(ReplayBakeTest, CancelDuringScanKeepsOldReplay)
{
  MakeBag(bag_, TwoBursts());
  RunBake(Options());
  const auto before = Snapshot(out_);
  BakeOptions options = Options();
  options.force = true;
  EXPECT_THROW(RunBake(options, []() {return true;}), std::runtime_error);
  EXPECT_EQ(Snapshot(out_), before);  // 前の再生用 bag は消えていない
}

TEST_F(ReplayBakeTest, CancelDuringCopyLeavesNoIndexAndNextRunRebuilds)
{
  std::vector<Msg> msgs;
  for (int i = 0; i < 4000; ++i) {
    msgs.push_back({"/x", S(0.001 * i)});
  }
  MakeBag(bag_, msgs);
  // 1 回目の読み（4000 メッセージ）は通し、2 回目の写しの途中で止める
  size_t calls = 0;
  size_t total_calls = 0;
  RunBake(Options(), [&total_calls]() {++total_calls; return false;});
  std::filesystem::remove_all(out_);
  ASSERT_GE(total_calls, 4u);  // 取り消しの確認が、読みと写しの両方で何度か呼ばれている
  const size_t stop_at = total_calls * 3 / 4;  // 全体の 3/4 = 写しの半ば
  EXPECT_THROW(
    RunBake(Options(), [&calls, stop_at]() {return ++calls > stop_at;}), std::runtime_error);
  EXPECT_FALSE(std::filesystem::exists(out_ / rabbits_gui::REPLAY_INDEX_FILE));
  const BakeReport retry = RunBake(Options());
  EXPECT_EQ(retry.status, BakeStatus::BAKED);
  EXPECT_EQ(ReadBag(out_).size(), 4000u);
}

}  // namespace
