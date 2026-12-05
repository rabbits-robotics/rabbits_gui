#include "rabbits_gui/core/replay_bake.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <optional>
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

#include "rabbits_gui/core/bag_scanner.hpp"
#include "rabbits_gui/core/replay_index.hpp"

namespace rabbits_gui
{

namespace
{

// 再生用 bag のフォルダにあってよいファイルか
bool IsReplayBagFile(const std::filesystem::directory_entry & entry)
{
  if (!entry.is_regular_file()) {
    return false;
  }
  const std::filesystem::path name = entry.path().filename();
  return name == "metadata.yaml" || name == REPLAY_INDEX_FILE || name.extension() == ".mcap";
}

// 焼き込みが作ったフォルダだと分かるか: 索引がある、またはフォルダ名が .replay で終わる。
// 記録した bag のフォルダも中身は metadata.yaml と mcap だけなので、ファイルの種類だけでは区別が付かない
bool LooksLikeReplayFolder(const std::filesystem::path & output)
{
  if (std::filesystem::is_regular_file(output / REPLAY_INDEX_FILE)) {
    return true;
  }
  const std::string name = std::filesystem::weakly_canonical(output).filename().string();
  const std::string suffix = ".replay";
  return name.size() > suffix.size() &&
         name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// inner が outer と同じ場所か、その下にあるか
bool IsInside(const std::filesystem::path & inner, const std::filesystem::path & outer)
{
  const std::filesystem::path relative =
    std::filesystem::weakly_canonical(inner).lexically_relative(
    std::filesystem::weakly_canonical(outer));
  return !relative.empty() && relative.begin()->string() != "..";
}

// 出力先を消してよいか確かめる。焼き込みが作ったものだと分からないとき、
// 再生用 bag のファイル以外があるときは例外（何も消さない）
void CheckRemovable(const std::filesystem::path & output)
{
  if (!LooksLikeReplayFolder(output)) {
    throw std::runtime_error(
            "refusing to overwrite " + output.string() + ": it does not look like a replay bag " +
            "made by replay_bake (no " + REPLAY_INDEX_FILE + ", and the folder name does not " +
            "end with .replay). Delete it by hand if it is not needed");
  }
  for (const auto & entry : std::filesystem::directory_iterator(output)) {
    if (!IsReplayBagFile(entry)) {
      throw std::runtime_error(
              "refusing to overwrite " + output.string() + ": it contains " +
              entry.path().filename().string() + ", which is not part of a replay bag");
    }
  }
}

// 取り消しを尋ねる間隔（メッセージ数）
constexpr uint64_t CANCEL_CHECK_EVERY = 256;

void ThrowIfCancelled(const std::function<bool()> & cancelled)
{
  if (cancelled && cancelled()) {
    throw std::runtime_error("cancelled");
  }
}

rosbag2_storage::StorageOptions InputStorage(const std::string & uri)
{
  rosbag2_storage::StorageOptions storage;
  storage.uri = uri;  // storage_id は空のまま（metadata.yaml から決まる）
  return storage;
}

// 足すメッセージを時刻順に書く
void WriteAdded(
  rosbag2_cpp::Writer & writer, std::vector<AddedMessage> & added, BakeReport & report)
{
  std::stable_sort(
    added.begin(), added.end(),
    [](const AddedMessage & a, const AddedMessage & b) {return a.t_ns < b.t_ns;});
  const rcutils_allocator_t allocator = rcutils_get_default_allocator();
  for (const AddedMessage & a : added) {
    auto data = std::shared_ptr<rcutils_uint8_array_t>(
      new rcutils_uint8_array_t(rcutils_get_zero_initialized_uint8_array()),
      [](rcutils_uint8_array_t * array) {
        const rcutils_ret_t ret = rcutils_uint8_array_fini(array);
        static_cast<void>(ret);
        delete array;
      });
    if (rcutils_uint8_array_init(data.get(), a.cdr.size(), &allocator) != RCUTILS_RET_OK) {
      throw std::runtime_error("out of memory while adding a message to " + a.topic);
    }
    if (!a.cdr.empty()) {
      std::memcpy(data->buffer, a.cdr.data(), a.cdr.size());
    }
    data->buffer_length = a.cdr.size();
    auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
    message->serialized_data = data;
    message->recv_timestamp = a.t_ns;
    message->send_timestamp = a.t_ns;
    message->topic_name = a.topic;
    writer.write(message);
    ++report.messages_written;
    ++report.messages_added;
  }
  added.clear();
}

}  // namespace

std::string DefaultOutputUri(const std::string & bag_uri)
{
  std::string trimmed = bag_uri;
  while (trimmed.size() > 1 && trimmed.back() == '/') {
    trimmed.pop_back();
  }
  return trimmed + ".replay";
}

std::string HashParams(std::vector<std::pair<std::string, std::string>> name_values)
{
  std::sort(name_values.begin(), name_values.end());
  uint64_t hash = 0xcbf29ce484222325ull;  // FNV-1a 64 bit
  const auto feed = [&hash](const std::string & text) {
      for (const char c : text) {
        hash ^= static_cast<uint8_t>(c);
        hash *= 0x100000001b3ull;
      }
      hash ^= 0xffu;  // 区切り。名前と値の境目が違えば、別の値になる
      hash *= 0x100000001b3ull;
    };
  for (const auto & [name, value] : name_values) {
    feed(name);
    feed(value);
  }
  char text[17];
  std::snprintf(text, sizeof(text), "%016llx", static_cast<unsigned long long>(hash));
  return text;
}

BakeReport RunBake(
  const BakeOptions & options, const std::function<bool()> & cancelled,
  const std::vector<BakeAddon *> & addons)
{
  const std::filesystem::path bag(options.bag_uri);
  if (!std::filesystem::is_directory(bag)) {
    throw std::runtime_error("bag folder not found: " + options.bag_uri);
  }
  BakeReport report;
  report.output_uri =
    options.output_uri.empty() ? DefaultOutputUri(options.bag_uri) : options.output_uri;
  const std::filesystem::path output(report.output_uri);
  if (IsInside(output, bag)) {
    throw std::runtime_error(
            "output is the source bag folder or inside it (the source bag is read-only): " +
            report.output_uri);
  }
  const std::string source_bag = std::filesystem::weakly_canonical(bag).filename().string();
  const std::string index_path = (output / REPLAY_INDEX_FILE).string();

  const bool output_exists = std::filesystem::exists(output);
  if (output_exists) {
    if (!std::filesystem::is_directory(output)) {
      throw std::runtime_error("output exists and is not a folder: " + report.output_uri);
    }
    if (!options.force) {
      const std::optional<ReplayIndex> existing = LoadReplayIndex(index_path);
      if (existing.has_value() && existing->bake_version == ReplayIndex::BAKE_VERSION &&
        existing->source_bag == source_bag && existing->params_hash == options.params_hash)
      {
        report.status = BakeStatus::UP_TO_DATE;
        report.index = *existing;
        return report;
      }
    }
    CheckRemovable(output);  // 先に確かめて早く止める。消すのは、元の bag が読めると分かってから
  }

  try {
    // 1 回目: 時刻とトピック名だけを見て、残す範囲と区間を決める
    BagScanner scanner(options.scan);
    std::vector<rosbag2_storage::TopicMetadata> topics;
    std::vector<rosbag2_storage::MessageDefinition> definitions;
    std::string storage_id;
    {
      rosbag2_cpp::Reader reader;
      reader.open(InputStorage(options.bag_uri));
      uint64_t read = 0;
      while (reader.has_next()) {
        if (read++ % CANCEL_CHECK_EVERY == 0) {
          ThrowIfCancelled(cancelled);
        }
        const std::shared_ptr<rosbag2_storage::SerializedBagMessage> message = reader.read_next();
        MessageKind kind = MessageKind::OTHER;
        if (message->topic_name == options.alive_topic) {
          kind = MessageKind::ALIVE;
        } else if (message->topic_name == options.reboot_topic) {
          kind = MessageKind::REBOOT;
        }
        scanner.Add(message->recv_timestamp, kind);
      }
      topics = reader.get_all_topics_and_types();
      reader.get_all_message_definitions(definitions);
      storage_id = reader.get_metadata().storage_identifier;
    }
    const ScanResult scan = scanner.Finish();
    if (scan.empty) {
      throw std::runtime_error("bag has no messages");
    }

    // 2 回目: 残す範囲をそのまま写す
    ThrowIfCancelled(cancelled);  // ここを過ぎると、前の再生用 bag を消す
    if (output_exists) {
      CheckRemovable(output);  // 1 回目の読みの間に中身が変わっていないか、消す直前にもう一度
      std::filesystem::remove_all(output);
    }
    {
      rosbag2_cpp::Reader reader;
      reader.open(InputStorage(options.bag_uri));
      reader.seek(scan.start_ns);
      rosbag2_storage::StorageOptions out;
      out.uri = report.output_uri;
      out.storage_id = storage_id;
      rosbag2_cpp::Writer writer;
      writer.open(out);
      for (rosbag2_storage::TopicMetadata topic : topics) {
        topic.id = 0;  // 出力側の storage が振り直す
        const auto definition = std::find_if(
          definitions.begin(), definitions.end(),
          [&topic](const rosbag2_storage::MessageDefinition & d) {
            return d.topic_type == topic.type;
          });
        if (definition != definitions.end()) {
          writer.create_topic(topic, *definition);
        } else {
          writer.create_topic(topic);
        }
      }
      // 足すトピック。元の bag に同じ型のトピックがあれば、QoS とメッセージの定義をそこから写す
      for (BakeAddon * addon : addons) {
        for (const AddedTopic & added_topic : addon->Topics()) {
          rosbag2_storage::TopicMetadata topic;
          const auto same_type = std::find_if(
            topics.begin(), topics.end(),
            [&added_topic](const rosbag2_storage::TopicMetadata & t) {
              return t.type == added_topic.type;
            });
          if (same_type != topics.end()) {
            topic = *same_type;
          }
          topic.id = 0;
          topic.name = added_topic.name;
          topic.type = added_topic.type;
          topic.serialization_format = "cdr";
          const auto definition = std::find_if(
            definitions.begin(), definitions.end(),
            [&topic](const rosbag2_storage::MessageDefinition & d) {
              return d.topic_type == topic.type;
            });
          if (definition != definitions.end()) {
            writer.create_topic(topic, *definition);
          } else {
            writer.create_topic(topic);
          }
        }
        addon->Begin(scan);
      }
      std::vector<AddedMessage> added;
      uint64_t read = 0;
      while (reader.has_next()) {
        if (read++ % CANCEL_CHECK_EVERY == 0) {
          ThrowIfCancelled(cancelled);
        }
        const std::shared_ptr<rosbag2_storage::SerializedBagMessage> message = reader.read_next();
        if (message->recv_timestamp < scan.start_ns) {
          continue;
        }
        for (BakeAddon * addon : addons) {
          addon->OnMessage(
            message->topic_name, message->recv_timestamp, message->serialized_data->buffer,
            message->serialized_data->buffer_length, added);
        }
        if (!added.empty()) {
          WriteAdded(writer, added, report);
        }
        writer.write(message);
        ++report.messages_written;
      }
      for (BakeAddon * addon : addons) {
        addon->End(scan.end_ns, added);
      }
      WriteAdded(writer, added, report);
    }

    // 索引は最後に書く（索引があれば、再生用 bag は書き終わっている）
    report.index.source_bag = source_bag;
    report.index.start_ns = scan.start_ns;
    report.index.end_ns = scan.end_ns;
    report.index.dropped_ns = scan.start_ns - scan.first_ns;
    report.index.alive = scan.alive;
    report.index.reboot_jumps = scan.reboot_jumps;
    report.index.params_hash = options.params_hash;
    SaveReplayIndex(report.index, index_path);
  } catch (const std::exception & e) {
    throw std::runtime_error("cannot bake " + options.bag_uri + ": " + e.what());
  }
  report.status = BakeStatus::BAKED;
  return report;
}

}  // namespace rabbits_gui
