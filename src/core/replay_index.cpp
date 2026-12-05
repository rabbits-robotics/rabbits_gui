#include "rabbits_gui/core/replay_index.hpp"

#include <fstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace rabbits_gui
{

namespace
{

// キーが無ければ、キーの名前を入れた例外にする（yaml-cpp の例外はキーの名前を言わない）
YAML::Node Required(const YAML::Node & node, const char * key)
{
  const YAML::Node value = node[key];
  if (!value.IsDefined() || value.IsNull()) {
    throw std::runtime_error(std::string("missing key: ") + key);
  }
  return value;
}

}  // namespace

void SaveReplayIndex(const ReplayIndex & index, const std::string & path)
{
  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "bake_version" << YAML::Value << index.bake_version;
  out << YAML::Key << "source_bag" << YAML::Value << YAML::DoubleQuoted << index.source_bag;
  out << YAML::Key << "start_ns" << YAML::Value << index.start_ns;
  out << YAML::Key << "end_ns" << YAML::Value << index.end_ns;
  out << YAML::Key << "dropped_ns" << YAML::Value << index.dropped_ns;
  out << YAML::Key << "params_hash" << YAML::Value << YAML::DoubleQuoted << index.params_hash;
  out << YAML::Key << "alive" << YAML::Value << YAML::BeginSeq;
  for (const Span & span : index.alive) {
    out << YAML::Flow << YAML::BeginMap;
    out << YAML::Key << "start_ns" << YAML::Value << span.start_ns;
    out << YAML::Key << "end_ns" << YAML::Value << span.end_ns;
    out << YAML::EndMap;
  }
  out << YAML::EndSeq;
  out << YAML::Key << "reboot_jumps" << YAML::Value << YAML::Flow << YAML::BeginSeq;
  for (const int64_t jump : index.reboot_jumps) {
    out << jump;
  }
  out << YAML::EndSeq;
  out << YAML::EndMap;

  std::ofstream file(path);
  file << out.c_str() << "\n";
  file.close();
  if (!file) {
    throw std::runtime_error("cannot write replay index: " + path);
  }
}

std::optional<ReplayIndex> LoadReplayIndex(const std::string & path, std::string * error)
{
  try {
    const YAML::Node root = YAML::LoadFile(path);
    if (!root.IsMap()) {
      throw std::runtime_error("not a map");
    }
    ReplayIndex index;
    index.bake_version = Required(root, "bake_version").as<int>();
    index.source_bag = Required(root, "source_bag").as<std::string>();
    index.start_ns = Required(root, "start_ns").as<int64_t>();
    index.end_ns = Required(root, "end_ns").as<int64_t>();
    index.dropped_ns = Required(root, "dropped_ns").as<int64_t>();
    index.params_hash = Required(root, "params_hash").as<std::string>();
    for (const YAML::Node & span : Required(root, "alive")) {
      index.alive.push_back(
        {Required(span, "start_ns").as<int64_t>(), Required(span, "end_ns").as<int64_t>()});
    }
    for (const YAML::Node & jump : Required(root, "reboot_jumps")) {
      index.reboot_jumps.push_back(jump.as<int64_t>());
    }
    if (index.end_ns < index.start_ns) {
      throw std::runtime_error("end_ns is before start_ns");
    }
    return index;
  } catch (const std::exception & e) {
    // YAML::Exception（読めない、文法、型）も std::runtime_error の派生
    if (error != nullptr) {
      *error = path + ": " + e.what();
    }
    return std::nullopt;
  }
}

}  // namespace rabbits_gui
