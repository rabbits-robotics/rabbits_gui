#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "rabbits_gui/core/bag_scanner.hpp"

namespace
{

using rabbits_gui::BagScanner;
using rabbits_gui::MessageKind;
using rabbits_gui::ScanResult;

// 秒 → ns
int64_t S(double seconds)
{
  return std::llround(seconds * 1e9);
}

// from 秒から to 秒まで step 秒おきに kind を入れる（両端を含む）
void AddEvery(BagScanner & scanner, double from, double to, double step, MessageKind kind)
{
  const int count = static_cast<int>(std::llround((to - from) / step));
  for (int i = 0; i <= count; ++i) {
    scanner.Add(S(from + step * i), kind);
  }
}

TEST(BagScannerTest, EmptyWhenNothingAdded)
{
  BagScanner scanner;
  EXPECT_TRUE(scanner.Finish().empty);
}

TEST(BagScannerTest, NoJumpKeepsEverything)
{
  BagScanner scanner;
  scanner.Add(S(0), MessageKind::OTHER);
  scanner.Add(S(1), MessageKind::OTHER);
  scanner.Add(S(2), MessageKind::OTHER);
  const ScanResult r = scanner.Finish();
  EXPECT_FALSE(r.empty);
  EXPECT_EQ(r.first_ns, S(0));
  EXPECT_EQ(r.start_ns, S(0));
  EXPECT_EQ(r.end_ns, S(2));
}

TEST(BagScannerTest, DropsBeforeTheLastJump)
{
  BagScanner scanner;
  for (double t : {0.0, 10.0, 100.0, 101.0, 300.0, 301.0}) {
    scanner.Add(S(t), MessageKind::OTHER);
  }
  const ScanResult r = scanner.Finish();
  EXPECT_EQ(r.first_ns, S(0));
  EXPECT_EQ(r.start_ns, S(300));
  EXPECT_EQ(r.end_ns, S(301));
}

TEST(BagScannerTest, GapOfExactlyThresholdIsNotAJump)
{
  BagScanner scanner;
  scanner.Add(S(0), MessageKind::OTHER);
  scanner.Add(S(60), MessageKind::OTHER);
  EXPECT_EQ(scanner.Finish().start_ns, S(0));
}

TEST(BagScannerTest, AliveSpanSplitsOnGap)
{
  BagScanner scanner;
  // OTHER を 0.1 秒おきに流しながら、ALIVE を 10.0、10.1、10.2、11.0、11.1 秒に入れる
  for (int i = 0; i <= 20; ++i) {
    const double t = 10.0 + 0.1 * i;
    scanner.Add(S(t), MessageKind::OTHER);
    if (i <= 2 || i == 10 || i == 11) {
      scanner.Add(S(t), MessageKind::ALIVE);
    }
  }
  const ScanResult r = scanner.Finish();
  ASSERT_EQ(r.alive.size(), 2u);
  EXPECT_EQ(r.alive[0].start_ns, S(10.0));
  EXPECT_EQ(r.alive[0].end_ns, S(10.2));
  EXPECT_EQ(r.alive[1].start_ns, S(11.0));
  EXPECT_EQ(r.alive[1].end_ns, S(11.1));
}

TEST(BagScannerTest, ShortAliveGapJoins)
{
  BagScanner scanner;
  scanner.Add(S(10.0), MessageKind::ALIVE);
  scanner.Add(S(10.4), MessageKind::ALIVE);
  scanner.Add(S(10.8), MessageKind::ALIVE);
  const ScanResult r = scanner.Finish();
  ASSERT_EQ(r.alive.size(), 1u);
  EXPECT_EQ(r.alive[0].start_ns, S(10.0));
  EXPECT_EQ(r.alive[0].end_ns, S(10.8));
}

TEST(BagScannerTest, AliveBeforeJumpIsDropped)
{
  BagScanner scanner;
  scanner.Add(S(1), MessageKind::ALIVE);
  scanner.Add(S(1.1), MessageKind::ALIVE);
  scanner.Add(S(100), MessageKind::OTHER);
  scanner.Add(S(101), MessageKind::ALIVE);
  scanner.Add(S(101.1), MessageKind::ALIVE);
  const ScanResult r = scanner.Finish();
  EXPECT_EQ(r.start_ns, S(100));
  ASSERT_EQ(r.alive.size(), 1u);
  EXPECT_EQ(r.alive[0].start_ns, S(101));
  EXPECT_EQ(r.alive[0].end_ns, S(101.1));
}

TEST(BagScannerTest, RebootAtSpanHeadJumpsToSpanStart)
{
  BagScanner scanner;
  AddEvery(scanner, 10.00, 10.98, 0.01, MessageKind::ALIVE);
  scanner.Add(S(10.98), MessageKind::REBOOT);
  AddEvery(scanner, 10.99, 12.00, 0.01, MessageKind::ALIVE);
  const ScanResult r = scanner.Finish();
  ASSERT_EQ(r.reboot_jumps.size(), 1u);
  EXPECT_EQ(r.reboot_jumps[0], S(10.00));
}

TEST(BagScannerTest, RebootInMidSpanJumpsToItself)
{
  BagScanner scanner;
  AddEvery(scanner, 10.0, 15.0, 0.01, MessageKind::ALIVE);
  scanner.Add(S(15), MessageKind::REBOOT);
  AddEvery(scanner, 15.01, 20.0, 0.01, MessageKind::ALIVE);
  const ScanResult r = scanner.Finish();
  ASSERT_EQ(r.reboot_jumps.size(), 1u);
  EXPECT_EQ(r.reboot_jumps[0], S(15));
}

TEST(BagScannerTest, RebootOutsideAnySpanJumpsToItself)
{
  BagScanner scanner;
  AddEvery(scanner, 0.0, 3.0, 1.0, MessageKind::OTHER);
  scanner.Add(S(3), MessageKind::REBOOT);
  AddEvery(scanner, 4.0, 5.0, 1.0, MessageKind::OTHER);
  const ScanResult r = scanner.Finish();
  EXPECT_TRUE(r.alive.empty());
  ASSERT_EQ(r.reboot_jumps.size(), 1u);
  EXPECT_EQ(r.reboot_jumps[0], S(3));
}

TEST(BagScannerTest, TwoRebootsAtOneHeadGiveOneJump)
{
  BagScanner scanner;
  AddEvery(scanner, 10.00, 10.50, 0.01, MessageKind::ALIVE);
  scanner.Add(S(10.50), MessageKind::REBOOT);
  AddEvery(scanner, 10.51, 10.98, 0.01, MessageKind::ALIVE);
  scanner.Add(S(10.98), MessageKind::REBOOT);
  AddEvery(scanner, 10.99, 12.00, 0.01, MessageKind::ALIVE);
  const ScanResult r = scanner.Finish();
  ASSERT_EQ(r.reboot_jumps.size(), 1u);
  EXPECT_EQ(r.reboot_jumps[0], S(10));
}

TEST(BagScannerTest, ThreeSpansThreeJumps)
{
  // 2026-12-01 の bag と同じ形: 区間 3 つ、REBOOT は各始点の 0.98 秒後
  const double spans[3][2] = {{0.0, 10.2}, {64.4, 656.2}, {661.3, 697.3}};
  BagScanner scanner;
  for (const auto & span : spans) {
    AddEvery(scanner, span[0], span[0] + 0.9, 0.1, MessageKind::ALIVE);
    scanner.Add(S(span[0] + 0.98), MessageKind::REBOOT);
    AddEvery(scanner, span[0] + 1.0, span[1], 0.1, MessageKind::ALIVE);
  }
  const ScanResult r = scanner.Finish();
  ASSERT_EQ(r.alive.size(), 3u);
  ASSERT_EQ(r.reboot_jumps.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(r.alive[i].start_ns, S(spans[i][0]));
    EXPECT_EQ(r.reboot_jumps[i], r.alive[i].start_ns);
  }
}

}  // namespace
