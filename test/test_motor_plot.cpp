#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "rabbits_gui/core/motor_plot.hpp"

namespace
{

using rabbits_gui::EffortPlotValues;
using rabbits_gui::PlotJoint;
using rabbits_gui::PlotValue;
using rabbits_gui::TemperaturePlotValues;

// gamma の 10 関節（config/gamma.yaml と同じ並び）
std::vector<PlotJoint> Joints()
{
  return {
    {"yaw_joint", "yaw"}, {"pitch_joint", "pitch"},
    {"right_front_wheel_joint", "wheel_fr"}, {"left_front_wheel_joint", "wheel_fl"},
    {"right_back_wheel_joint", "wheel_br"}, {"left_back_wheel_joint", "wheel_bl"},
    {"right_front_leg_joint", "leg_fr"}, {"left_front_leg_joint", "leg_fl"},
    {"right_back_leg_joint", "leg_br"}, {"left_back_leg_joint", "leg_bl"}};
}

std::vector<std::string> Names()
{
  std::vector<std::string> names;
  for (const PlotJoint & joint : Joints()) {
    names.push_back(joint.joint);
  }
  return names;
}

// 短い名前の値。無ければ −1
float ValueOf(const std::vector<PlotValue> & values, const std::string & short_name)
{
  for (const PlotValue & value : values) {
    if (value.short_name == short_name) {
      return value.value;
    }
  }
  return -1.0f;
}

TEST(MotorPlotTest, PicksByNameNotByIndex)
{
  std::vector<std::string> names = Names();
  std::vector<double> efforts = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0};
  std::reverse(names.begin(), names.end());
  std::reverse(efforts.begin(), efforts.end());
  const std::vector<PlotValue> values = EffortPlotValues(Joints(), names, efforts);
  ASSERT_EQ(values.size(), 10u);
  // 返る順は joints の順
  EXPECT_EQ(values[0].short_name, "yaw");
  EXPECT_EQ(values[9].short_name, "leg_bl");
  EXPECT_FLOAT_EQ(values[0].value, 1.0f);
  EXPECT_FLOAT_EQ(ValueOf(values, "wheel_br"), 5.0f);
  EXPECT_FLOAT_EQ(values[9].value, 10.0f);
}

TEST(MotorPlotTest, NegativeEffortBecomesPositive)
{
  const std::vector<PlotValue> values = EffortPlotValues(Joints(), {"yaw_joint"}, {-7.9});
  ASSERT_EQ(values.size(), 1u);
  EXPECT_EQ(values[0].short_name, "yaw");
  EXPECT_FLOAT_EQ(values[0].value, 7.9f);
}

TEST(MotorPlotTest, MissingJointIsSkipped)
{
  // 復電の直後は、関節が 8 → 9 → 10 と増える
  std::vector<std::string> names = Names();
  names.pop_back();
  const std::vector<double> efforts(9, 0.5);
  const std::vector<PlotValue> values = EffortPlotValues(Joints(), names, efforts);
  EXPECT_EQ(values.size(), 9u);
  EXPECT_FLOAT_EQ(ValueOf(values, "leg_bl"), -1.0f);
  EXPECT_FLOAT_EQ(ValueOf(values, "leg_br"), 0.5f);
}

TEST(MotorPlotTest, ShortEffortArrayIsSkipped)
{
  const std::vector<double> efforts(8, 0.5);  // name は 10 個、effort は 8 個
  const std::vector<PlotValue> values = EffortPlotValues(Joints(), Names(), efforts);
  EXPECT_EQ(values.size(), 8u);
  EXPECT_FLOAT_EQ(ValueOf(values, "leg_fl"), 0.5f);   // 8 番目
  EXPECT_FLOAT_EQ(ValueOf(values, "leg_br"), -1.0f);  // 9 番目は値が無い
}

TEST(MotorPlotTest, UnknownJointIsIgnored)
{
  const std::vector<PlotValue> values =
    EffortPlotValues(Joints(), {"roll_joint", "yaw_joint"}, {9.0, 1.5});
  ASSERT_EQ(values.size(), 1u);
  EXPECT_EQ(values[0].short_name, "yaw");
  EXPECT_FLOAT_EQ(values[0].value, 1.5f);
}

TEST(MotorPlotTest, EmptyMessageGivesNothing)
{
  EXPECT_TRUE(EffortPlotValues(Joints(), {}, {}).empty());
}

TEST(MotorPlotTest, NanEffortIsSkipped)
{
  const std::vector<PlotValue> values = EffortPlotValues(
    Joints(), {"yaw_joint", "pitch_joint"}, {std::nan(""), 0.3});
  ASSERT_EQ(values.size(), 1u);
  EXPECT_EQ(values[0].short_name, "pitch");
}

TEST(MotorPlotTest, TemperatureIsLookedUpByName)
{
  const std::vector<PlotValue> values = TemperaturePlotValues(
    Joints(), {"left_back_leg_joint", "yaw_joint"}, {52.5f, 41.0f});
  ASSERT_EQ(values.size(), 2u);
  // 返る順は joints の順
  EXPECT_EQ(values[0].short_name, "yaw");
  EXPECT_FLOAT_EQ(values[0].value, 41.0f);
  EXPECT_EQ(values[1].short_name, "leg_bl");
  EXPECT_FLOAT_EQ(values[1].value, 52.5f);
}

TEST(MotorPlotTest, TemperatureOfMissingJointIsSkipped)
{
  const std::vector<PlotValue> values =
    TemperaturePlotValues(Joints(), {"roll_joint", "yaw_joint"}, {30.0f, 41.0f});
  ASSERT_EQ(values.size(), 1u);
  EXPECT_EQ(values[0].short_name, "yaw");
  EXPECT_FLOAT_EQ(values[0].value, 41.0f);
}

TEST(MotorPlotTest, TemperatureIsNotClamped)
{
  // 範囲を超えた値も、負の値も、そのまま返す（絶対値にしない）
  const std::vector<PlotValue> values = TemperaturePlotValues(
    Joints(), {"right_back_wheel_joint", "yaw_joint"}, {194.0f, -5.0f});
  ASSERT_EQ(values.size(), 2u);
  EXPECT_FLOAT_EQ(ValueOf(values, "wheel_br"), 194.0f);
  EXPECT_FLOAT_EQ(values[0].value, -5.0f);
}

TEST(MotorPlotTest, NanTemperatureIsSkipped)
{
  const std::vector<PlotValue> values = TemperaturePlotValues(
    Joints(), {"yaw_joint", "pitch_joint"}, {std::nanf(""), 33.0f});
  ASSERT_EQ(values.size(), 1u);
  EXPECT_EQ(values[0].short_name, "pitch");
  EXPECT_FLOAT_EQ(values[0].value, 33.0f);
}

TEST(MotorPlotTest, TemperatureShorterThanNamesIsCut)
{
  const std::vector<PlotValue> values =
    TemperaturePlotValues(Joints(), {"yaw_joint", "pitch_joint"}, {41.0f});
  ASSERT_EQ(values.size(), 1u);
  EXPECT_EQ(values[0].short_name, "yaw");
}

TEST(MotorPlotTest, EmptyStatusGivesNoTemperature)
{
  EXPECT_TRUE(TemperaturePlotValues(Joints(), {}, {}).empty());
}

}  // namespace
