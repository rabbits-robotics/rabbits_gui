#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <rabcl/controller/omni_drive.hpp>

#include "rabbits_gui/core/replay_bake.hpp"
#include "rabbits_gui/node/odometry_addon.hpp"
#include "rabbits_gui/types/replay_types.hpp"

namespace
{

using rabbits_gui::AddedMessage;
using rabbits_gui::OdometryAddon;
using rabbits_gui::OdometryAddonConfig;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::JointState;
using tf2_msgs::msg::TFMessage;

constexpr int64_t START = 1'796'000'000'000'000'000;
constexpr int64_t TICK = 10'000'000;
constexpr double WHEEL_D = 0.075;
constexpr double BODY_D = 0.328;

int64_t S(double seconds)
{
  return std::llround(seconds * 1e9);
}

OdometryAddonConfig Config()
{
  OdometryAddonConfig c;
  c.odometry.wheel_d = WHEEL_D;
  c.odometry.body_d = BODY_D;
  c.odometry.imu_settle_ns = 0;  // IMU を届いた瞬間から使う（待つ決まりは OdometryIntegrator のテストで見る）
  c.wheel_joints = {"right_front_wheel_joint", "left_front_wheel_joint",
    "right_back_wheel_joint", "left_back_wheel_joint"};
  return c;
}

template<typename T>
std::vector<uint8_t> Cdr(const T & msg)
{
  rclcpp::Serialization<T> serialization;
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&msg, &serialized);
  const rcl_serialized_message_t & raw = serialized.get_rcl_serialized_message();
  return std::vector<uint8_t>(raw.buffer, raw.buffer + raw.buffer_length);
}

TFMessage Decode(const AddedMessage & added)
{
  rclcpp::SerializedMessage serialized(added.cdr.size());
  rcl_serialized_message_t & raw = serialized.get_rcl_serialized_message();
  std::memcpy(raw.buffer, added.cdr.data(), added.cdr.size());
  raw.buffer_length = added.cdr.size();
  TFMessage msg;
  rclcpp::Serialization<TFMessage> serialization;
  serialization.deserialize_message(&serialized, &msg);
  return msg;
}

template<typename T>
void Send(
  OdometryAddon & addon, const std::string & topic, int64_t t_ns, const T & msg,
  std::vector<AddedMessage> & out)
{
  const std::vector<uint8_t> cdr = Cdr(msg);
  addon.OnMessage(topic, t_ns, cdr.data(), cdr.size(), out);
}

// 車体の速度（vx, vy, wz）で走っているときの joint_states。首 Yaw の実角も入れる
JointState Joints(double vx, double vy, double wz, double neck_yaw = 0.0)
{
  rabcl::OmniDrive omni(WHEEL_D, BODY_D);
  double w[4];
  omni.CalcVel(vx, vy, wz, w[0], w[1], w[2], w[3]);
  JointState msg;
  msg.name = {"yaw_joint", "pitch_joint", "right_front_wheel_joint", "left_front_wheel_joint",
    "right_back_wheel_joint", "left_back_wheel_joint"};
  msg.position = {neck_yaw, 0.0, 0.0, 0.0, 0.0, 0.0};
  msg.velocity = {0.0, 0.0, w[0], w[1], w[2], w[3]};
  return msg;
}

// ヨーだけ回した IMU
Imu ImuYaw(double yaw)
{
  Imu msg;
  msg.orientation.z = std::sin(yaw / 2.0);
  msg.orientation.w = std::cos(yaw / 2.0);
  return msg;
}

rabbits_gui::ScanResult Scan()
{
  rabbits_gui::ScanResult scan;
  scan.empty = false;
  scan.first_ns = START;
  scan.start_ns = START;
  scan.end_ns = START + S(10.0);
  return scan;
}

// TF の 2 つ目の変換（base_position → base_footprint）のヨー
double YawOf(const TFMessage & msg)
{
  const auto & q = msg.transforms.at(1).transform.rotation;
  return 2.0 * std::atan2(q.z, q.w);
}

// joint_states を 10 ms ごとに seconds 流す（始点の 10 ms 後から）
void Drive(
  OdometryAddon & addon, const JointState & joints, double from_s, double to_s,
  std::vector<AddedMessage> & out)
{
  for (int64_t t = START + S(from_s) + TICK; t <= START + S(to_s); t += TICK) {
    Send(addon, "/joint_states", t, joints, out);
  }
}

TEST(OdometryAddon, TopicIsTf)
{
  OdometryAddon addon(Config());
  const std::vector<rabbits_gui::AddedTopic> topics = addon.Topics();
  ASSERT_EQ(topics.size(), 1u);
  EXPECT_EQ(topics[0].name, "/tf");
  EXPECT_EQ(topics[0].type, "tf2_msgs/msg/TFMessage");
}

TEST(OdometryAddon, WritesTwoTransformsPerJointState)
{
  OdometryAddon addon(Config());
  std::vector<AddedMessage> out;
  addon.Begin(Scan());
  Drive(addon, Joints(0.5, 0.0, 0.0), 0.0, 1.0, out);
  ASSERT_EQ(out.size(), 100u);  // joint_states と同じ数
  for (size_t i = 0; i < out.size(); ++i) {
    EXPECT_EQ(out[i].topic, "/tf");
    EXPECT_EQ(out[i].t_ns, START + static_cast<int64_t>(i + 1) * TICK) << "message " << i;
  }
  const TFMessage last = Decode(out.back());
  ASSERT_EQ(last.transforms.size(), 2u);
  EXPECT_EQ(last.transforms[0].header.frame_id, "odom");
  EXPECT_EQ(last.transforms[0].child_frame_id, "base_position");
  EXPECT_EQ(last.transforms[1].header.frame_id, "base_position");
  EXPECT_EQ(last.transforms[1].child_frame_id, "base_footprint");
  EXPECT_EQ(rclcpp::Time(last.transforms[0].header.stamp).nanoseconds(), out.back().t_ns);
  EXPECT_EQ(rclcpp::Time(last.transforms[1].header.stamp).nanoseconds(), out.back().t_ns);
  EXPECT_NEAR(last.transforms[0].transform.translation.x, 0.5 * 0.99, 0.01);  // 0.5 m/s × 0.99 秒
  EXPECT_NEAR(last.transforms[0].transform.translation.y, 0.0, 1e-6);
}

TEST(OdometryAddon, PositionFrameHasNoRotationAndFootprintHasNoTranslation)
{
  OdometryAddon addon(Config());
  std::vector<AddedMessage> out;
  addon.Begin(Scan());
  Drive(addon, Joints(0.4, 0.1, 1.0), 0.0, 1.0, out);
  const TFMessage last = Decode(out.back());
  ASSERT_EQ(last.transforms.size(), 2u);
  // 1 つ目は位置だけ
  EXPECT_GT(std::hypot(
      last.transforms[0].transform.translation.x, last.transforms[0].transform.translation.y), 0.2);
  EXPECT_DOUBLE_EQ(last.transforms[0].transform.translation.z, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[0].transform.rotation.x, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[0].transform.rotation.y, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[0].transform.rotation.z, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[0].transform.rotation.w, 1.0);
  // 2 つ目は向き（ヨー）だけ
  EXPECT_DOUBLE_EQ(last.transforms[1].transform.translation.x, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[1].transform.translation.y, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[1].transform.translation.z, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[1].transform.rotation.x, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[1].transform.rotation.y, 0.0);
  EXPECT_NEAR(YawOf(last), 0.99, 0.01);  // 1.0 rad/s × 0.99 秒
}

TEST(OdometryAddon, WheelsAreLookedUpByName)
{
  JointState shuffled = Joints(0.4, 0.1, 0.5);
  // 並びを逆にする
  JointState reversed;
  for (size_t i = shuffled.name.size(); i-- > 0; ) {
    reversed.name.push_back(shuffled.name[i]);
    reversed.position.push_back(shuffled.position[i]);
    reversed.velocity.push_back(shuffled.velocity[i]);
  }
  OdometryAddon a(Config());
  OdometryAddon b(Config());
  std::vector<AddedMessage> out_a;
  std::vector<AddedMessage> out_b;
  a.Begin(Scan());
  b.Begin(Scan());
  Drive(a, shuffled, 0.0, 1.0, out_a);
  Drive(b, reversed, 0.0, 1.0, out_b);
  const TFMessage ta = Decode(out_a.back());
  const TFMessage tb = Decode(out_b.back());
  EXPECT_GT(std::fabs(ta.transforms[0].transform.translation.x), 0.2);
  EXPECT_DOUBLE_EQ(
    tb.transforms[0].transform.translation.x, ta.transforms[0].transform.translation.x);
  EXPECT_DOUBLE_EQ(
    tb.transforms[0].transform.translation.y, ta.transforms[0].transform.translation.y);
  EXPECT_DOUBLE_EQ(YawOf(tb), YawOf(ta));
}

TEST(OdometryAddon, MissingWheelJointIsSkipped)
{
  JointState three = Joints(0.5, 0.0, 0.0);
  three.name.pop_back();  // 左後の車輪が無い
  three.position.pop_back();
  three.velocity.pop_back();
  OdometryAddon addon(Config());
  std::vector<AddedMessage> out;
  addon.Begin(Scan());
  EXPECT_NO_THROW(Drive(addon, three, 0.0, 1.0, out));
  ASSERT_EQ(out.size(), 100u);  // TF は出る（最後の位置 = 原点のまま）
  const TFMessage last = Decode(out.back());
  EXPECT_DOUBLE_EQ(last.transforms[0].transform.translation.x, 0.0);
  EXPECT_DOUBLE_EQ(last.transforms[0].transform.translation.y, 0.0);
}

TEST(OdometryAddon, VelocityShorterThanNamesIsSkipped)
{
  JointState broken = Joints(0.5, 0.0, 0.0);
  broken.velocity.resize(3);  // 名前は 6 つ、速度は 3 つ
  OdometryAddon addon(Config());
  std::vector<AddedMessage> out;
  addon.Begin(Scan());
  EXPECT_NO_THROW(Drive(addon, broken, 0.0, 0.5, out));
  ASSERT_FALSE(out.empty());
  EXPECT_DOUBLE_EQ(Decode(out.back()).transforms[0].transform.translation.x, 0.0);
}

TEST(OdometryAddon, ImuYawAndNeckYawAreUsed)
{
  OdometryAddon addon(Config());
  std::vector<AddedMessage> out;
  addon.Begin(Scan());
  for (int64_t t = START + TICK; t <= START + S(1.0); t += TICK) {
    // 頭は地面に対して動かず（IMU のヨー 0）、首が −1.0 rad へ回る = 胴体が +1.0 rad 回った。車輪は止まっている
    const double neck = -1.0 * (t - START) * 1e-9;
    Send(addon, "/imu/data", t - 2'000'000, ImuYaw(0.0), out);
    Send(addon, "/joint_states", t, Joints(0.0, 0.0, 0.0, neck), out);
  }
  // IMU は、その前に届いた joint_states の首の角度と組になる（10 ms 前の値）
  EXPECT_NEAR(YawOf(Decode(out.back())), 0.99, 0.02);
}

TEST(OdometryAddon, InvalidQuaternionIsIgnored)
{
  const auto run = [](const Imu * imu) {
      OdometryAddon addon(Config());
      std::vector<AddedMessage> out;
      addon.Begin(Scan());
      for (int64_t t = START + TICK; t <= START + S(1.0); t += TICK) {
        if (imu != nullptr) {
          Send(addon, "/imu/data", t - 2'000'000, *imu, out);
        }
        Send(addon, "/joint_states", t, Joints(0.0, 0.0, 1.0), out);
      }
      return YawOf(Decode(out.back()));
    };
  const double from_wheels = run(nullptr);
  EXPECT_NEAR(from_wheels, 0.99, 0.01);
  Imu zero;
  zero.orientation.w = 0.0;  // 四元数が全部 0
  EXPECT_DOUBLE_EQ(run(&zero), from_wheels);
  Imu nan = ImuYaw(0.0);
  nan.orientation.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(run(&nan), from_wheels);
  // 有効な IMU なら、そちらを使う（ヨー 0 のまま = 回っていない）
  const Imu still = ImuYaw(0.0);
  EXPECT_NEAR(run(&still), 0.0, 1e-6);
}

TEST(OdometryAddon, MalformedMessagesAreIgnored)
{
  OdometryAddon addon(Config());
  std::vector<AddedMessage> out;
  addon.Begin(Scan());
  const std::vector<uint8_t> garbage = {0x00, 0x01, 0x00, 0x00, 0xff, 0xff, 0xff, 0x7f, 0x01};
  EXPECT_NO_THROW(
    addon.OnMessage("/joint_states", START + S(0.01), garbage.data(), garbage.size(), out));
  EXPECT_NO_THROW(
    addon.OnMessage("/imu/data", START + S(0.02), garbage.data(), garbage.size(), out));
  EXPECT_NO_THROW(addon.OnMessage("/joint_states", START + S(0.03), garbage.data(), 0, out));
  EXPECT_NO_THROW(addon.End(START + S(0.05), out));
  EXPECT_TRUE(out.empty());  // 位置を出せるメッセージが無く、0.1 秒もたっていない
}

TEST(OdometryAddon, HoldsPoseAfterJointStatesStop)
{
  OdometryAddon addon(Config());
  std::vector<AddedMessage> out;
  addon.Begin(Scan());
  Drive(addon, Joints(0.5, 0.0, 0.0), 0.0, 1.0, out);
  ASSERT_EQ(out.size(), 100u);
  const double last_x = Decode(out.back()).transforms[0].transform.translation.x;
  // joint_states が止まり、ほかのトピックだけが 2 秒流れる
  for (int64_t t = START + S(1.0) + TICK; t <= START + S(3.0); t += TICK) {
    Send(addon, "/reference_command", t, std_msgs::msg::Empty(), out);
  }
  addon.End(START + S(3.0), out);
  ASSERT_EQ(out.size(), 120u);  // 0.1 秒ごとに 20 個
  for (size_t i = 100; i < out.size(); ++i) {
    EXPECT_EQ(out[i].t_ns, START + S(1.0) + static_cast<int64_t>(i - 99) * S(0.1));
    const TFMessage held = Decode(out[i]);
    EXPECT_DOUBLE_EQ(held.transforms[0].transform.translation.x, last_x);
    EXPECT_EQ(rclcpp::Time(held.transforms[0].header.stamp).nanoseconds(), out[i].t_ns);
  }
}

TEST(OdometryAddon, HoldsOriginBeforeFirstJointStates)
{
  OdometryAddon addon(Config());
  std::vector<AddedMessage> out;
  addon.Begin(Scan());
  addon.End(START + S(1.0), out);
  ASSERT_EQ(out.size(), 10u);
  EXPECT_DOUBLE_EQ(Decode(out.back()).transforms[0].transform.translation.x, 0.0);
}

TEST(OdometryAddon, InvalidConfigThrows)
{
  OdometryAddonConfig three = Config();
  three.wheel_joints.pop_back();
  EXPECT_THROW(OdometryAddon addon(three), std::invalid_argument);
}

// ---- 焼き込み（RunBake）に付けたとき ----

TEST(OdometryBake, BakeAddsTf)
{
  const std::filesystem::path root =
    std::filesystem::temp_directory_path() / "rabbits_gui_odometry_addon_BakeAddsTf";
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);
  const std::filesystem::path bag = root / "20261203-000057";
  const std::filesystem::path out = root / "20261203-000057.replay";
  {
    rosbag2_cpp::Writer writer;
    rosbag2_storage::StorageOptions storage;
    storage.uri = bag.string();
    storage.storage_id = "mcap";
    writer.open(storage);
    for (int64_t t = START + TICK; t <= START + S(2.0); t += TICK) {
      writer.write(Joints(0.5, 0.0, 0.0), "/joint_states", rclcpp::Time(t));
    }
  }
  OdometryAddon addon(Config());
  rabbits_gui::BakeOptions options;
  options.bag_uri = bag.string();
  const rabbits_gui::BakeReport report = rabbits_gui::RunBake(options, nullptr, {&addon});
  EXPECT_EQ(report.status, rabbits_gui::BakeStatus::BAKED);

  rosbag2_cpp::Reader reader;
  reader.open(out.string());
  bool has_tf = false;
  for (const rosbag2_storage::TopicMetadata & topic : reader.get_all_topics_and_types()) {
    has_tf = has_tf || (topic.name == "/tf" && topic.type == "tf2_msgs/msg/TFMessage");
  }
  EXPECT_TRUE(has_tf);
  std::map<std::string, size_t> counts;
  while (reader.has_next()) {
    ++counts[reader.read_next()->topic_name];
  }
  EXPECT_EQ(counts["/joint_states"], 200u);
  EXPECT_EQ(counts["/tf"], 200u);
  EXPECT_EQ(report.messages_added, 200u);
  std::filesystem::remove_all(root);
}

}  // namespace
