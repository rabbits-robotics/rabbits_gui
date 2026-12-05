#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "rabbits_gui/core/input_history.hpp"

namespace
{

using rabbits_gui::InputHistory;

// 秒 → ns
int64_t S(double seconds)
{
  return std::llround(seconds * 1e9);
}

struct Delta
{
  int dx;
  int dy;
};

Delta SumAt(const InputHistory & history, double seconds)
{
  Delta delta = {99, 99};
  history.Sum(S(seconds), delta.dx, delta.dy);
  return delta;
}

TEST(InputHistoryTest, SumsWithinWindow)
{
  InputHistory history;
  history.Add(S(10.00), 3, -1);
  history.Add(S(10.05), 2, -2);
  const Delta delta = SumAt(history, 10.08);
  EXPECT_EQ(delta.dx, 5);
  EXPECT_EQ(delta.dy, -3);
}

TEST(InputHistoryTest, DropsOlderThanWindow)
{
  InputHistory history;
  history.Add(S(10.00), 3, -1);
  history.Add(S(10.05), 2, -2);
  const Delta delta = SumAt(history, 10.12);  // 10.00 の分は 0.1 秒より古い
  EXPECT_EQ(delta.dx, 2);
  EXPECT_EQ(delta.dy, -2);
}

TEST(InputHistoryTest, EmptyAfterWindow)
{
  InputHistory history;
  history.Add(S(10.00), 3, -1);
  history.Add(S(10.05), 2, -2);
  const Delta delta = SumAt(history, 10.30);
  EXPECT_EQ(delta.dx, 0);
  EXPECT_EQ(delta.dy, 0);
}

TEST(InputHistoryTest, SumWithNoInputIsZero)
{
  const InputHistory history;
  const Delta delta = SumAt(history, 1.0);
  EXPECT_EQ(delta.dx, 0);
  EXPECT_EQ(delta.dy, 0);
}

TEST(InputHistoryTest, TimeWentBackwardClears)
{
  // スライダーで巻き戻したとき、戻る前の移動量を引きずらない
  InputHistory history;
  history.Add(S(10), 5, 5);
  history.Add(S(3), 1, 1);
  const Delta delta = SumAt(history, 3.01);
  EXPECT_EQ(delta.dx, 1);
  EXPECT_EQ(delta.dy, 1);
  EXPECT_EQ(history.size(), 1u);
}

TEST(InputHistoryTest, SumBeforeLastAddIsZero)
{
  InputHistory history;
  history.Add(S(10), 5, 5);
  const Delta delta = SumAt(history, 9.0);
  EXPECT_EQ(delta.dx, 0);
  EXPECT_EQ(delta.dy, 0);
}

TEST(InputHistoryTest, StaleBeforeAnyInput)
{
  const InputHistory history;
  EXPECT_TRUE(history.Stale(S(1)));
}

TEST(InputHistoryTest, FreshThenStale)
{
  InputHistory history;
  history.Add(S(10), 0, 0);
  EXPECT_FALSE(history.Stale(S(10)));    // 時刻が止まっている間（再生の一時停止）は古くならない
  EXPECT_FALSE(history.Stale(S(10.4)));
  EXPECT_TRUE(history.Stale(S(10.6)));
}

TEST(InputHistoryTest, StaleWhenTimeWentBackward)
{
  InputHistory history;
  history.Add(S(10), 0, 0);
  EXPECT_TRUE(history.Stale(S(5)));
}

TEST(InputHistoryTest, DoesNotGrowWithoutBound)
{
  InputHistory history;
  for (int i = 0; i < 100000; ++i) {
    history.Add(S(0.001 * i), 1, 0);
  }
  EXPECT_LE(history.size(), 110u);  // 0.1 秒ぶん（約 100 個）
  const Delta delta = SumAt(history, 99.999);
  EXPECT_GE(delta.dx, 95);
  EXPECT_LE(delta.dx, 101);
}

}  // namespace
