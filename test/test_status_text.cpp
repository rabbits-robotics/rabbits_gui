#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>

#include "rabbits_gui/core/status_text.hpp"

namespace
{

using rabbits_gui::IsFresh;
using rabbits_gui::ReferenceView;
using rabbits_gui::RobotView;
using rabbits_gui::StatusRules;
using rabbits_gui::StatusText;

// 秒 → ns
int64_t S(double seconds)
{
  return std::llround(seconds * 1e9);
}

// rabbits_interface が出す既定の指令: 走り（speed = 1）、安定化あり、車高 0.75、リーンなし
ReferenceView Reference()
{
  ReferenceView reference;
  reference.valid = true;
  reference.mode_name = {"load", "fire", "speed", "chassis", "stabilize"};
  reference.mode_value = {0, 0, 1, 0, 1};
  reference.body_height = 0.75f;
  reference.body_roll = 0.0f;
  return reference;
}

RobotView Robot()
{
  RobotView robot;
  robot.valid = true;
  robot.hp = 180;
  robot.max_hp = 200;
  robot.heat = 40;
  robot.max_heat = 90;
  return robot;
}

// 1 行目（モード）だけを取り出す
std::string ModeLine(const ReferenceView & reference)
{
  const std::string text = StatusText(reference, Robot(), StatusRules());
  return text.substr(0, text.find('\n'));
}

TEST(StatusTextTest, NormalDriving)
{
  EXPECT_EQ(
    StatusText(Reference(), Robot(), StatusRules()),
    "モード: 通常\nHP 180 / 200   熱量 40 / 90");
}

TEST(StatusTextTest, Spin)
{
  ReferenceView reference = Reference();
  reference.mode_value[3] = 1;  // chassis
  EXPECT_EQ(ModeLine(reference), "モード: 無限回転");
}

TEST(StatusTextTest, CrouchAndSlow)
{
  ReferenceView reference = Reference();
  reference.body_height = 0.0f;
  reference.mode_value[2] = 0;  // speed
  EXPECT_EQ(ModeLine(reference), "モード: しゃがみ / 低速");
}

TEST(StatusTextTest, SpinWithLeanLeft)
{
  ReferenceView reference = Reference();
  reference.mode_value[3] = 1;
  reference.body_roll = -0.15f;
  EXPECT_EQ(ModeLine(reference), "モード: 無限回転 / リーン 左");
}

TEST(StatusTextTest, LeanRight)
{
  ReferenceView reference = Reference();
  reference.body_roll = 0.15f;
  EXPECT_EQ(ModeLine(reference), "モード: リーン 右");
}

TEST(StatusTextTest, SmallRollIsNotLean)
{
  ReferenceView reference = Reference();
  reference.body_roll = 0.04f;
  EXPECT_EQ(ModeLine(reference), "モード: 通常");
}

TEST(StatusTextTest, AllAtOnceKeepsTheOrder)
{
  ReferenceView reference = Reference();
  reference.mode_value[3] = 1;
  reference.mode_value[2] = 0;
  reference.body_height = 0.0f;
  reference.body_roll = 0.15f;
  EXPECT_EQ(ModeLine(reference), "モード: 無限回転 / しゃがみ / リーン 右 / 低速");
}

TEST(StatusTextTest, NoReferenceShowsDashes)
{
  ReferenceView reference = Reference();
  reference.valid = false;
  EXPECT_EQ(
    StatusText(reference, Robot(), StatusRules()), "モード: --\nHP 180 / 200   熱量 40 / 90");
}

TEST(StatusTextTest, NoRobotShowsDashes)
{
  RobotView robot = Robot();
  robot.valid = false;
  EXPECT_EQ(
    StatusText(Reference(), robot, StatusRules()), "モード: 通常\nHP -- / --   熱量 -- / --");
}

TEST(StatusTextTest, MissingChassisModeIsNotSpin)
{
  ReferenceView reference = Reference();
  reference.mode_name = {"load", "fire", "speed", "stabilize"};
  reference.mode_value = {0, 0, 1, 1};
  EXPECT_EQ(ModeLine(reference), "モード: 通常");
}

TEST(StatusTextTest, ShortModeValueArray)
{
  ReferenceView reference = Reference();
  reference.mode_value = {0, 0};  // speed と chassis の値が無い
  EXPECT_EQ(ModeLine(reference), "モード: 通常");
}

TEST(StatusTextTest, UnknownModeNameIsIgnored)
{
  ReferenceView reference = Reference();
  reference.mode_name.push_back("turbo");
  reference.mode_value.push_back(1);
  EXPECT_EQ(ModeLine(reference), "モード: 通常");
}

TEST(StatusTextTest, EmptyModesWithValidReference)
{
  // モードの配列が空（「送らない」の意味）でも、車体姿勢からの判定は出す
  ReferenceView reference = Reference();
  reference.mode_name.clear();
  reference.mode_value.clear();
  reference.body_height = 0.0f;
  EXPECT_EQ(ModeLine(reference), "モード: しゃがみ");
}

TEST(StatusTextTest, RulesAreConfigurable)
{
  StatusRules rules;
  rules.chassis_mode = "drive";
  rules.spin_value = 2;
  ReferenceView reference = Reference();
  reference.mode_name[3] = "drive";
  reference.mode_value[3] = 2;
  const std::string text = StatusText(reference, Robot(), rules);
  EXPECT_EQ(text.substr(0, text.find('\n')), "モード: 無限回転");
}

TEST(IsFreshTest, FreshWithinTimeout)
{
  EXPECT_TRUE(IsFresh(S(10), S(10.9), S(1)));
  EXPECT_FALSE(IsFresh(S(10), S(11.1), S(1)));
}

TEST(IsFreshTest, TimeWentBackwardIsStale)
{
  EXPECT_FALSE(IsFresh(S(10), S(9), S(1)));
}

}  // namespace
