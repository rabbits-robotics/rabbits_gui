#include "rabbits_gui/core/status_text.hpp"

#include <cstddef>
#include <vector>

namespace rabbits_gui
{

namespace
{

// 名前で引いたモードの値が value と同じか。モードが無い、値が無いときは false
bool ModeIs(const ReferenceView & reference, const std::string & name, uint8_t value)
{
  for (size_t i = 0; i < reference.mode_name.size() && i < reference.mode_value.size(); ++i) {
    if (reference.mode_name[i] == name) {
      return reference.mode_value[i] == value;
    }
  }
  return false;
}

std::string ModeLine(const ReferenceView & reference, const StatusRules & rules)
{
  if (!reference.valid) {
    return "モード: --";
  }
  std::vector<std::string> parts;
  if (ModeIs(reference, rules.chassis_mode, rules.spin_value)) {
    parts.push_back("無限回転");
  }
  if (reference.body_height < rules.crouch_height) {
    parts.push_back("しゃがみ");
  }
  if (reference.body_roll < -rules.lean_roll) {
    parts.push_back("リーン 左");
  } else if (reference.body_roll > rules.lean_roll) {
    parts.push_back("リーン 右");
  }
  if (ModeIs(reference, rules.speed_mode, rules.slow_value)) {
    parts.push_back("低速");
  }
  if (parts.empty()) {
    return "モード: 通常";
  }
  std::string line = "モード: ";
  for (size_t i = 0; i < parts.size(); ++i) {
    line += (i == 0 ? "" : " / ") + parts[i];
  }
  return line;
}

std::string RobotLine(const RobotView & robot)
{
  if (!robot.valid) {
    return "HP -- / -- | 熱量 -- / --";
  }
  return "HP " + std::to_string(robot.hp) + " / " + std::to_string(robot.max_hp) +
         " | 熱量 " + std::to_string(robot.heat) + " / " + std::to_string(robot.max_heat);
}

}  // namespace

std::string StatusText(
  const ReferenceView & reference, const RobotView & robot, const StatusRules & rules)
{
  return ModeLine(reference, rules) + "\n" + RobotLine(robot);
}

bool IsFresh(int64_t last_ns, int64_t now_ns, int64_t timeout_ns)
{
  return now_ns >= last_ns && now_ns - last_ns <= timeout_ns;
}

}  // namespace rabbits_gui
