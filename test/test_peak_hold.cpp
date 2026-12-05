#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "rabbits_gui/core/peak_hold.hpp"

namespace
{

using rabbits_gui::PeakHold;

// 秒 → ns
int64_t S(double seconds)
{
  return std::llround(seconds * 1e9);
}

TEST(PeakHold, FirstValueComesBack)
{
  PeakHold hold(S(0.1));
  EXPECT_FLOAT_EQ(hold.Add(S(5.0), 1.5f), 1.5f);
}

TEST(PeakHold, KeepsThePeakForTheHoldTime)
{
  PeakHold hold(S(0.1));
  EXPECT_FLOAT_EQ(hold.Add(S(0.000), 1.0f), 1.0f);
  EXPECT_FLOAT_EQ(hold.Add(S(0.010), 5.0f), 5.0f);  // 山
  EXPECT_FLOAT_EQ(hold.Add(S(0.020), 2.0f), 5.0f);
  EXPECT_FLOAT_EQ(hold.Add(S(0.110), 0.5f), 5.0f);  // ちょうど 0.1 秒前の山は、まだ残す
  EXPECT_FLOAT_EQ(hold.Add(S(0.115), 0.5f), 2.0f);  // 山が消え、残りで最大の 2.0（0.020 秒）
  EXPECT_FLOAT_EQ(hold.Add(S(0.200), 0.3f), 0.5f);  // 2.0 も消え、0.110 / 0.115 秒の 0.5
}

TEST(PeakHold, RisingValuesComeBackAtOnce)
{
  PeakHold hold(S(0.1));
  EXPECT_FLOAT_EQ(hold.Add(S(0.00), 1.0f), 1.0f);
  EXPECT_FLOAT_EQ(hold.Add(S(0.01), 2.0f), 2.0f);
  EXPECT_FLOAT_EQ(hold.Add(S(0.02), 3.0f), 3.0f);
}

TEST(PeakHold, ZeroHoldPassesValuesThrough)
{
  PeakHold hold(0);
  EXPECT_FLOAT_EQ(hold.Add(S(0.00), 5.0f), 5.0f);
  EXPECT_FLOAT_EQ(hold.Add(S(0.01), 2.0f), 2.0f);
  EXPECT_FLOAT_EQ(hold.Add(S(0.02), 3.0f), 3.0f);
}

TEST(PeakHold, TimeGoingBackDropsTheHistory)
{
  PeakHold hold(S(0.1));
  EXPECT_FLOAT_EQ(hold.Add(S(1.00), 5.0f), 5.0f);
  EXPECT_FLOAT_EQ(hold.Add(S(0.95), 1.0f), 1.0f);  // 時刻が戻った
  EXPECT_EQ(hold.size(), 1u);
}

TEST(PeakHold, LongGapDropsTheHistory)
{
  PeakHold hold(S(0.1));
  EXPECT_FLOAT_EQ(hold.Add(S(0.0), 5.0f), 5.0f);
  EXPECT_FLOAT_EQ(hold.Add(S(10.0), 1.0f), 1.0f);
  EXPECT_EQ(hold.size(), 1u);
}

TEST(PeakHold, DoesNotGrowWithoutLimit)
{
  PeakHold hold(S(0.1));
  // 下がり続ける値は、保持時間ぶん全部を覚えておく必要がある（1 ms 間隔なら 101 個まで）
  for (int i = 0; i < 1000; ++i) {
    hold.Add(S(i * 0.001), 1000.0f - static_cast<float>(i));
  }
  EXPECT_LE(hold.size(), 101u);
  // 同じ値が続くときは、最新の 1 個だけでよい
  for (int i = 1000; i < 2000; ++i) {
    hold.Add(S(i * 0.001), 0.0f);
  }
  EXPECT_LE(hold.size(), 2u);
}

TEST(PeakHold, NegativeHoldThrows)
{
  EXPECT_THROW(PeakHold(-1), std::invalid_argument);
}

}  // namespace
