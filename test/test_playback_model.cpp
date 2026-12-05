#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <optional>

#include "rabbits_gui/core/playback_model.hpp"

namespace
{

using rabbits_gui::PlaybackModel;
using rabbits_gui::ReplayIndex;

// 秒 → ns
int64_t S(double seconds)
{
  return std::llround(seconds * 1e9);
}

// 始点 1000 秒、終点 1717 秒（長さ 717 秒）、復電のジャンプ先 1227、1400、1600 秒
ReplayIndex Sample()
{
  ReplayIndex index;
  index.start_ns = S(1000);
  index.end_ns = S(1717);
  index.alive = {{S(1227), S(1392)}};
  index.reboot_jumps = {S(1227), S(1400), S(1600)};
  return index;
}

TEST(PlaybackModelTest, SliderEndsMapToStartAndEnd)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.start_ns(), S(1000));
  EXPECT_EQ(model.end_ns(), S(1717));
  EXPECT_EQ(model.SliderFromTime(S(1000)), 0);
  EXPECT_EQ(model.SliderFromTime(S(1717)), PlaybackModel::SLIDER_MAX);
  EXPECT_EQ(model.TimeFromSlider(0), S(1000));
  EXPECT_EQ(model.TimeFromSlider(PlaybackModel::SLIDER_MAX), S(1717));
}

TEST(PlaybackModelTest, SliderRoundTripWithinOneStep)
{
  const PlaybackModel model(Sample());
  const int64_t step = (S(1717) - S(1000)) / PlaybackModel::SLIDER_MAX;
  for (double t : {1000.01, 1123.456, 1358.5, 1716.99}) {
    const int64_t back = model.TimeFromSlider(model.SliderFromTime(S(t)));
    EXPECT_LE(std::llabs(back - S(t)), step) << t;
  }
}

TEST(PlaybackModelTest, SliderClampsOutOfRange)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.SliderFromTime(S(0)), 0);
  EXPECT_EQ(model.SliderFromTime(S(9999)), PlaybackModel::SLIDER_MAX);
  EXPECT_EQ(model.TimeFromSlider(-5), S(1000));
  EXPECT_EQ(model.TimeFromSlider(PlaybackModel::SLIDER_MAX + 5), S(1717));
}

TEST(PlaybackModelTest, ZeroLengthIndexNeverDivides)
{
  ReplayIndex index;
  index.start_ns = S(1000);
  index.end_ns = S(1000);
  const PlaybackModel model(index);
  EXPECT_EQ(model.SliderFromTime(S(1000)), 0);
  EXPECT_EQ(model.SliderFromTime(S(2000)), 0);
  EXPECT_EQ(model.TimeFromSlider(5000), S(1000));
  EXPECT_EQ(model.FormatLength(), "00:00.0");
}

TEST(PlaybackModelTest, NextJumpLandsOneSecondBefore)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.NextJump(S(1000)), std::optional<int64_t>(S(1226)));
}

TEST(PlaybackModelTest, NextJumpSkipsTheOneJustLanded)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.NextJump(S(1226)), std::optional<int64_t>(S(1399)));
}

TEST(PlaybackModelTest, NextJumpNoneAfterLast)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.NextJump(S(1650)), std::nullopt);
}

TEST(PlaybackModelTest, PrevJumpWithinGraceGoesOneBack)
{
  const PlaybackModel model(Sample());
  // 1399 秒に着地してから 1 秒しか経っていない → もう 1 つ前へ
  EXPECT_EQ(model.PrevJump(S(1400)), std::optional<int64_t>(S(1226)));
}

TEST(PlaybackModelTest, PrevJumpAfterGraceRestartsCurrent)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.PrevJump(S(1405)), std::optional<int64_t>(S(1399)));
}

TEST(PlaybackModelTest, PrevJumpNoneBeforeFirst)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.PrevJump(S(1100)), std::nullopt);
}

TEST(PlaybackModelTest, JumpNearStartClampsToStart)
{
  ReplayIndex index = Sample();
  index.reboot_jumps = {S(1000.5)};
  const PlaybackModel model(index);
  EXPECT_EQ(model.PrevJump(S(1010)), std::optional<int64_t>(S(1000)));  // 始点で下限
  EXPECT_EQ(model.NextJump(S(1000)), std::nullopt);                     // 着地が今と同じ
}

TEST(PlaybackModelTest, NoJumpsGivesNullopt)
{
  ReplayIndex index = Sample();
  index.reboot_jumps.clear();
  const PlaybackModel model(index);
  EXPECT_EQ(model.NextJump(S(1000)), std::nullopt);
  EXPECT_EQ(model.PrevJump(S(1700)), std::nullopt);
  EXPECT_TRUE(model.jump_marks().empty());
}

TEST(PlaybackModelTest, AtEndUsesRate)
{
  const PlaybackModel model(Sample());
  EXPECT_FALSE(model.AtEnd(S(1716.6), 1.0));
  EXPECT_TRUE(model.AtEnd(S(1716.8), 1.0));
  EXPECT_TRUE(model.AtEnd(S(1716.6), 2.0));    // 2 倍速なら 0.6 秒手前から
  EXPECT_FALSE(model.AtEnd(S(1716.6), 0.25));  // 遅くしても 0.3 秒手前より広げない
  EXPECT_TRUE(model.AtEnd(S(1800), 1.0));
}

// 終点へそのまま飛ぶと、--loop のプレーヤーは頭へ戻ってしまう。飛び先は「自動で止まる位置」までに収める
TEST(PlaybackModelTest, ClampSeekStopsWhereAutoPauseCatchesIt)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.ClampSeek(S(1500), 1.0), S(1500));    // 途中はそのまま
  EXPECT_EQ(model.ClampSeek(S(1717), 1.0), S(1716.7));  // 終点 → 0.3 秒手前
  EXPECT_EQ(model.ClampSeek(S(9999), 1.0), S(1716.7));
  EXPECT_EQ(model.ClampSeek(S(1717), 2.0), S(1716.4));  // 2 倍速なら 0.6 秒手前
  EXPECT_EQ(model.ClampSeek(S(0), 1.0), S(1000));       // 始点より前 → 始点
  EXPECT_TRUE(model.AtEnd(model.ClampSeek(S(1717), 1.0), 1.0));  // 着いた先で自動停止が掛かる
}

TEST(PlaybackModelTest, ClampSeekOnShortIndexNeverGoesBeforeStart)
{
  ReplayIndex index;
  index.start_ns = S(1000);
  index.end_ns = S(1000.1);  // 自動停止の余白（0.3 秒）より短い
  const PlaybackModel model(index);
  EXPECT_EQ(model.ClampSeek(S(1000.1), 1.0), S(1000));
}

TEST(PlaybackModelTest, FormatElapsed)
{
  const PlaybackModel model(Sample());
  EXPECT_EQ(model.FormatElapsed(S(1000)), "00:00.0");
  EXPECT_EQ(model.FormatElapsed(S(1192.4)), "03:12.4");
  EXPECT_EQ(model.FormatLength(), "11:57.0");
  EXPECT_EQ(model.FormatElapsed(S(0)), "00:00.0");     // 範囲外は丸める
  EXPECT_EQ(model.FormatElapsed(S(9999)), "11:57.0");
}

TEST(PlaybackModelTest, ExposesAliveSpansAndJumpMarks)
{
  const PlaybackModel model(Sample());
  ASSERT_EQ(model.alive().size(), 1u);
  EXPECT_EQ(model.alive()[0].start_ns, S(1227));
  ASSERT_EQ(model.jump_marks().size(), 3u);
  EXPECT_EQ(model.jump_marks()[1], S(1400));  // 印はジャンプ先そのもの（1 秒前ではない）
}

TEST(PlaybackModelTest, TimeJumpedDetectsGoingBack)
{
  // 巻き戻し、ループで頭に戻る
  EXPECT_TRUE(PlaybackModel::TimeJumped(S(100.0), S(99.5)));
  EXPECT_TRUE(PlaybackModel::TimeJumped(S(100.0), S(10.0)));
  EXPECT_FALSE(PlaybackModel::TimeJumped(S(100.0), S(99.6)));  // 0.5 秒未満の揺れは飛びにしない
}

TEST(PlaybackModelTest, TimeJumpedDetectsLeapForward)
{
  EXPECT_TRUE(PlaybackModel::TimeJumped(S(100.0), S(102.0)));
  EXPECT_TRUE(PlaybackModel::TimeJumped(S(100.0), S(500.0)));
  EXPECT_FALSE(PlaybackModel::TimeJumped(S(100.0), S(101.9)));
}

TEST(PlaybackModelTest, TimeJumpedIsFalseForNormalPlayback)
{
  EXPECT_FALSE(PlaybackModel::TimeJumped(S(100.0), S(100.0)));  // 一時停止
  EXPECT_FALSE(PlaybackModel::TimeJumped(S(100.0), S(100.1)));  // 等速、パネルの 1 周期
  EXPECT_FALSE(PlaybackModel::TimeJumped(S(100.0), S(100.2)));  // 2 倍速
  EXPECT_FALSE(PlaybackModel::TimeJumped(S(100.0), S(101.0)));  // 画面が重くて周期が延びた
}

}  // namespace
