# gamma 実機の rviz 表示（Command / Actual）実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** ファームがモータに出している指令（Command）を上りメッセージ `MOTOR_COMMAND` で PC に返し、rviz に Command と Actual の 2 体のロボットモデルを重ねて表示する。Actual の胴体は IMU のロール・ピッチで傾ける。

**Architecture:** rabcl に `MOTOR_COMMAND`（0x05）を足し、bridge が `motor_commands`（JointState）に写す。rabbits_description のミキサーと robot_state_publisher を `command` / `actual` の 2 組起動して frame_prefix で TF を分け、新パッケージ rabbits_gui の `imu_footprint_node` が `base_footprint → actual/base_link` を IMU から出す。gamma_linkage.yaml の読み込みと接地点の計算は description のライブラリに寄せ、ミキサー・偽ファーム・gui が共有する。

**Tech Stack:** ROS 2 Jazzy、C++17、ament_cmake、gtest、tf2、robot_state_publisher、rviz2、ESP-IDF（gamma_turret_fw）

**Spec:** `rabbits_ws/src/rabbits_gui/docs/superpowers/specs/2026-11-01-rviz-command-actual-design.md`

## Global Constraints

- コミットは **ステージしてユーザーのレビューと明示的な承認を得てから**。各タスクの Commit ステップは「`git add` → 承認待ち → `git commit`」の意味。コミットメッセージは 1 行の日本語、経緯は書かない、Co-Authored-By は付けない。
- 実装は C++（launch のみ Python）。定数は `UPPER_SNAKE_CASE`。include は外部 `<>`、自リポジトリ `""`、グループを空行で分ける。
- rabcl に機体の値を書かない。rabbits_bridge に機体固有のコードを書かない。rabbits_description は rabbits_msgs に依存しない。rabcl_ros2 は rclcpp に依存しない。
- ファームのコードは実機で `MOTOR_COMMAND` が届くのを確認してからコミットする（Task 13）。
- 新リポジトリは「# rabbits_gui」1 行の README.md だけの initial commit から始める。
- ROS 2 のビルドとテストはコンテナで行う。rabbits_ws をマウントした開発コンテナ（イメージ `vsc-rabbits_ws-64eebc85a2f7f7f8fc094d1fab48b065e81969bd53c2ad8c3934a4351b19fee2`）を使い、以下を「`WS_TEST <pkg>`」と書く:
  ```bash
  docker exec -w /home/ubuntu/rabbits_ws <container> bash -lc \
    "source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=42 && \
     colcon build --packages-up-to <pkg> && colcon test --packages-select <pkg> && colcon test-result --verbose"
  ```
  コンテナが無ければ `docker run -d --name ws_dev -v <rabbits_ws の絶対パス>:/home/ubuntu/rabbits_ws --user ubuntu -w /home/ubuntu/rabbits_ws <image> sleep infinity` で作る。
- ファームのビルドは PowerShell から `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run`（cwd = `fw_ws/gamma_turret_fw`）、1 つずつ。
- 関節名（11 個、番号順）: `yaw_joint, pitch_joint, roll_joint, right_front_wheel_joint, left_front_wheel_joint, right_back_wheel_joint, left_back_wheel_joint, right_front_leg_joint, left_front_leg_joint, right_back_leg_joint, left_back_leg_joint`。脚の順は FR, FL, BR, BL。
- `MOTOR_COMMAND`: type 0x05、1 関節 13 B（`id u8, position f32, velocity f32, effort f32`）、`MAX_MOTOR_COMMANDS = 19`。
- gamma_linkage.yaml のパラメータ名は `linkage.*`。`leg_azimuth` は `linkage.leg_azimuth`（4 要素、FR, FL, BR, BL）に新設し、ミキサーの既定値と偽ファームの `leg.azimuth` は消す。

## Review Focus

1. **`MOTOR_COMMAND` の count 0** を bridge が受けたとき、空の `JointState` を発行しない（`JOINT_STATE` と同じ扱い）。→ Task 3 のテスト `EmptyMotorCommandIsNotPublished`。
2. **`imu/data` の orientation がゼロ四元数**（未初期化）のとき、imu_footprint_node が NaN を TF に出さず `legs` に落ちる。→ Task 10 のテスト `ZeroQuaternionFallsBackToLegs`。
3. **脚の関節が 1 つも入っていない `joint_states`**（車輪だけ、首だけ）でも imu_footprint_node は直前の脚姿勢で TF を出し続ける。→ Task 10 のテスト `KeepsLastLegPoseWhenLegsAbsent`。
4. **ミキサーの `fill_zero_joints` に入力側にもある名前**が含まれるとき、関節が重複しない。→ Task 6 のテスト `DoesNotDuplicateJointsPresentInInput`。
5. **BODY_POSE を一度も受けていない偽ファーム**の `MOTOR_COMMAND` に脚が入らない（ファームの「指令を送った関節だけ」と同じ）。→ Task 8 のテスト `MotorCommandsExcludeLegsBeforeBodyPose`。

---

## ファイル構成

| リポジトリ | 作る / 変える |
|---|---|
| rabcl | `include/rabcl/protocol/protocol.hpp`、`src/protocol/protocol.cpp`、`test/test_protocol.cpp`、`docs/superpowers/specs/2026-10-22-robot-protocol-design.md`（上り表に 1 行） |
| rabcl_ros2 | `include/rabcl_ros2/convert.hpp`、`src/convert.cpp`、`test/test_convert.cpp`、`README.md` |
| rabbits_bridge | `include/rabbits_bridge/robot_bridge_node.hpp`、`src/robot_bridge_node.cpp`、`test/test_robot_bridge.cpp`、`README.md` |
| rabbits_description | 新規 `include/rabbits_description/linkage_params.hpp`、`src/linkage_params.cpp`、`include/rabbits_description/footprint.hpp`、`src/footprint.cpp`、`test/test_linkage_params.cpp`、`test/test_footprint.cpp`。変更 `config/gamma_linkage.yaml`、`src/linkage_state_publisher.cpp`、`include/.../linkage_state_publisher.hpp`、`test/test_linkage_state_publisher.cpp`、`CMakeLists.txt`、`README.md` |
| rabbits_sim | `include/rabbits_sim/robot_model.hpp`、`include/rabbits_sim/gamma_model.hpp`、`src/gamma_model.cpp`、`src/fake_firmware.cpp`、`src/gamma_fake_node.cpp`、`config/gamma.yaml`、`test/test_gamma_model.cpp`、`test/test_fake_firmware.cpp`、`package.xml`、`.repos`、`CMakeLists.txt`、`README.md` |
| rabbits_gui（新規） | `README.md`、`package.xml`、`CMakeLists.txt`、`.repos`、`.github/workflows/ci.yml`、`include/rabbits_gui/imu_footprint_node.hpp`、`src/imu_footprint_node.cpp`、`test/test_imu_footprint_node.cpp`、`config/gamma.yaml`、`launch/gamma_rviz.launch.py`、`rviz/gamma.rviz`、`docs/superpowers/specs/…`、`docs/superpowers/plans/…` |
| rabbits_bringup | `launch/gamma.launch.py`、`launch/gamma_sim.launch.py`、削除 `rviz/gamma.rviz`、`package.xml`、`gamma.repos`、`README.md` |
| rabbits_ws | `default_package_list.repos`、`ci.repos` |
| gamma_turret_fw | `src/comm.hpp`、`src/comm.cpp`、`src/control.hpp`、`src/control.cpp`、`src/main.cpp`、`README.md`、サブモジュール `components/rabcl` |

---

### Task 1: rabcl に `MOTOR_COMMAND` を足す

**Files:**
- Modify: `rabbits_ws/src/rabcl/include/rabcl/protocol/protocol.hpp`
- Modify: `rabbits_ws/src/rabcl/src/protocol/protocol.cpp`
- Modify: `rabbits_ws/src/rabcl/docs/superpowers/specs/2026-10-22-robot-protocol-design.md`（4 章の上り表、`enum class Type` の行）
- Test: `rabbits_ws/src/rabcl/test/test_protocol.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace rabcl::protocol {
  constexpr uint8_t MAX_MOTOR_COMMANDS = 19;   // 1 + 19 * 13 = 248 B
  enum class Type : uint8_t { ..., MOTOR_COMMAND = 0x05, ... };
  struct MotorCommand { uint8_t id; float position; float velocity; float effort; };
  constexpr uint8_t MOTOR_COMMAND_ITEM_LEN = 13;
  size_t EncodeMotorCommand(const MotorCommand * cmds, uint8_t count, uint8_t * buf, size_t cap);
  bool DecodeMotorCommand(const uint8_t * payload, uint8_t len, MotorCommand * cmds, uint8_t max, uint8_t & count);
  }
  ```
  `Encode*` は容量不足・個数超過で 0、`Decode*` は `len != 1 + count * 13` または `count > max` で false（既存の JointState と同じ約束）。

- [ ] **Step 1: 失敗するテストを書く**（`test_protocol.cpp` の `EncodeJointStateRejectsMoreThan14` の後に追加）

```cpp
TEST(Protocol, MotorCommandRoundTrip)
{
  const MotorCommand in[3] = {
    {0, 1.5f, 0.0f, 0.25f},
    {3, 0.0f, -12.5f, 0.0f},
    {10, 0.835f, 0.0f, -0.1f},
  };
  uint8_t buf[MAX_FRAME];
  const size_t n = EncodeMotorCommand(in, 3, buf, sizeof(buf));
  ASSERT_EQ(n, 5u + 1u + 13u * 3u);
  EXPECT_EQ(buf[2], static_cast<uint8_t>(Type::MOTOR_COMMAND));
  MotorCommand out[3] = {};
  uint8_t count = 0;
  ASSERT_TRUE(DecodeMotorCommand(&buf[4], buf[3], out, 3, count));
  ASSERT_EQ(count, 3);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(out[i].id, in[i].id);
    EXPECT_FLOAT_EQ(out[i].position, in[i].position);
    EXPECT_FLOAT_EQ(out[i].velocity, in[i].velocity);
    EXPECT_FLOAT_EQ(out[i].effort, in[i].effort);
  }
}

TEST(Protocol, MotorCommandEmptyRoundTrip)
{
  uint8_t buf[MAX_FRAME];
  const size_t n = EncodeMotorCommand(nullptr, 0, buf, sizeof(buf));
  ASSERT_EQ(n, 6u);
  MotorCommand out[1] = {};
  uint8_t count = 7;
  ASSERT_TRUE(DecodeMotorCommand(&buf[4], buf[3], out, 1, count));
  EXPECT_EQ(count, 0);
}

TEST(Protocol, MotorCommandDecodeRejectsWrongLen)
{
  const MotorCommand in[2] = {{0, 0, 0, 0}, {1, 0, 0, 0}};
  uint8_t buf[MAX_FRAME];
  ASSERT_GT(EncodeMotorCommand(in, 2, buf, sizeof(buf)), 0u);
  MotorCommand out[2] = {};
  uint8_t count = 0;
  EXPECT_FALSE(DecodeMotorCommand(&buf[4], static_cast<uint8_t>(buf[3] + 1), out, 2, count));
}

TEST(Protocol, EncodeMotorCommandRejectsMoreThan19)
{
  MotorCommand in[20] = {};
  uint8_t buf[MAX_FRAME];
  EXPECT_EQ(EncodeMotorCommand(in, 20, buf, sizeof(buf)), 0u);
  EXPECT_GT(EncodeMotorCommand(in, 19, buf, sizeof(buf)), 0u);
}
```

- [ ] **Step 2: 失敗を確認**

Run: `WS_TEST rabcl`
Expected: コンパイルエラー（`MotorCommand` / `EncodeMotorCommand` が未定義）

- [ ] **Step 3: `protocol.hpp` に Interfaces の宣言を足し、`protocol.cpp` に `EncodeJointState` / `DecodeJointState` と同じ形で実装する**

`Type` の enum コメント（上り 0x00〜0x7F）はそのまま。ヘッダ先頭のコメントに「MOTOR_COMMAND: マイコンがそのティックにモータへ送った指令（Command）。位置制御は position、速度制御は velocity、使わないほうは 0。effort はフィードフォワード」を 1 行足す。

- [ ] **Step 4: テストが通ることを確認**

Run: `WS_TEST rabcl`
Expected: `test_protocol` を含む全テスト PASS、lint も PASS

- [ ] **Step 5: 設計書の表に行を足す**

`2026-10-22-robot-protocol-design.md` の上り表（0x04 `SYSTEM` の次）に:
`| 0x05 | MOTOR_COMMAND | count u8 + count × { id u8, position f32 [rad], velocity f32 [rad/s], effort f32 } | 制御周期ごと。そのティックにモータへ指令を送った関節だけ（2026-11-01 追加、Command の可視化用。位置制御の関節は position、速度制御は velocity、使わないほうは 0） |`
同じ文書の `enum class Type` の行にも `MOTOR_COMMAND = 0x05` を足す。

- [ ] **Step 6: Commit**（rabcl）

```bash
git add include/rabcl/protocol/protocol.hpp src/protocol/protocol.cpp test/test_protocol.cpp docs/superpowers/specs/2026-10-22-robot-protocol-design.md
# ユーザーの承認後
git commit -m "上りに MOTOR_COMMAND を追加する"
```

---

### Task 2: rabcl_ros2 に `MotorCommandsToMsg` を足す

**Files:**
- Modify: `rabbits_ws/src/rabcl_ros2/include/rabcl_ros2/convert.hpp`
- Modify: `rabbits_ws/src/rabcl_ros2/src/convert.cpp`
- Modify: `rabbits_ws/src/rabcl_ros2/README.md`（構成表の `Convert` の行に関数名を足す）
- Test: `rabbits_ws/src/rabcl_ros2/test/test_convert.cpp`

**Interfaces:**
- Consumes: Task 1 の `rabcl::protocol::MotorCommand`
- Produces:
  ```cpp
  static bool Convert::MotorCommandsToMsg(
    const rabcl::protocol::MotorCommand * cmds, uint8_t count,
    const std::vector<std::string> & names, sensor_msgs::msg::JointState & msg);
  ```
  `JointStatesToMsg` と同じ: 名前は `names[id]`、`id >= names.size()` は飛ばして false を返す。`position` / `velocity` / `effort` を写す。

- [ ] **Step 1: 失敗するテストを書く**（`JointStatesToMsgSkipsUnknownId` の後）

```cpp
TEST(Convert, MotorCommandsToMsgUsesNamesByIndex)
{
  const MotorCommand cmds[2] = {{2, 1.0f, 2.0f, 3.0f}, {0, -1.0f, -2.0f, -3.0f}};
  const std::vector<std::string> names = {"a", "b", "c"};
  sensor_msgs::msg::JointState msg;
  EXPECT_TRUE(Convert::MotorCommandsToMsg(cmds, 2, names, msg));
  ASSERT_EQ(msg.name.size(), 2u);
  EXPECT_EQ(msg.name[0], "c");
  EXPECT_EQ(msg.name[1], "a");
  EXPECT_DOUBLE_EQ(msg.position[0], 1.0);
  EXPECT_DOUBLE_EQ(msg.velocity[0], 2.0);
  EXPECT_DOUBLE_EQ(msg.effort[0], 3.0);
  EXPECT_DOUBLE_EQ(msg.position[1], -1.0);
}

TEST(Convert, MotorCommandsToMsgSkipsUnknownId)
{
  const MotorCommand cmds[2] = {{5, 1.0f, 0, 0}, {1, 2.0f, 0, 0}};
  const std::vector<std::string> names = {"a", "b", "c"};
  sensor_msgs::msg::JointState msg;
  EXPECT_FALSE(Convert::MotorCommandsToMsg(cmds, 2, names, msg));
  ASSERT_EQ(msg.name.size(), 1u);
  EXPECT_EQ(msg.name[0], "b");
}
```

（`using rabcl::protocol::MotorCommand;` をファイル先頭の using 群に足す）

- [ ] **Step 2: 失敗を確認**

Run: `WS_TEST rabcl_ros2`
Expected: コンパイルエラー（`MotorCommandsToMsg` が未定義）

- [ ] **Step 3: 宣言と実装を足す**（`JointStatesToMsg` の直後。実装は `JointStatesToMsg` の本体から temperature / error を除いた形）

- [ ] **Step 4: テストが通ることを確認**

Run: `WS_TEST rabcl_ros2`
Expected: 全テスト PASS

- [ ] **Step 5: README の構成表の `convert.hpp` の行に `MotorCommandsToMsg`（`MOTOR_COMMAND` → `sensor_msgs/JointState`）を足す**

- [ ] **Step 6: Commit**（rabcl_ros2）

```bash
git add include/rabcl_ros2/convert.hpp src/convert.cpp test/test_convert.cpp README.md
# ユーザーの承認後
git commit -m "MOTOR_COMMAND を JointState に変換する関数を追加する"
```

---

### Task 3: rabbits_bridge が `motor_commands` を発行する

**Files:**
- Modify: `rabbits_ws/src/rabbits_bridge/include/rabbits_bridge/robot_bridge_node.hpp`（冒頭コメントの出力一覧、`motor_command_pub_` メンバ）
- Modify: `rabbits_ws/src/rabbits_bridge/src/robot_bridge_node.cpp`（`Init()` に publisher、`OnFrame` に `case proto::Type::MOTOR_COMMAND`）
- Modify: `rabbits_ws/src/rabbits_bridge/README.md`（robot_bridge のトピック表に 1 行）
- Test: `rabbits_ws/src/rabbits_bridge/test/test_robot_bridge.cpp`

**Interfaces:**
- Consumes: Task 1 の `DecodeMotorCommand`、Task 2 の `Convert::MotorCommandsToMsg`
- Produces: トピック `motor_commands`（`sensor_msgs/JointState`、`header.stamp` = 受信時刻、名前は `joints` パラメータ）

- [ ] **Step 1: 失敗するテストを書く**（フィクスチャに `WriteMotorCommand` を足し、`JointStateFramePublishesJointStates` の後に 2 本）

```cpp
  void WriteMotorCommand(const std::vector<proto::MotorCommand> & cmds)
  {
    uint8_t buf[proto::MAX_FRAME];
    const size_t n = proto::EncodeMotorCommand(
      cmds.data(), static_cast<uint8_t>(cmds.size()), buf, sizeof(buf));
    ASSERT_GT(n, 0u);
    WriteBytes(buf, n);
  }
```

```cpp
TEST_F(RobotBridgeTest, MotorCommandFramePublishesMotorCommands)
{
  sensor_msgs::msg::JointState::SharedPtr received;
  auto sub = node_->create_subscription<sensor_msgs::msg::JointState>(
    "motor_commands", 10, [&](sensor_msgs::msg::JointState::SharedPtr msg) {received = msg;});

  WriteMotorCommand({{0, 1.0f, 0.0f, 0.5f}, {2, 0.0f, -2.0f, 0.0f}});
  SpinFor(50);

  ASSERT_NE(received, nullptr);
  ASSERT_EQ(received->name.size(), 2u);
  EXPECT_EQ(received->name[0], "j0");
  EXPECT_EQ(received->name[1], "j2");
  EXPECT_DOUBLE_EQ(received->position[0], 1.0);
  EXPECT_DOUBLE_EQ(received->effort[0], 0.5);
  EXPECT_DOUBLE_EQ(received->velocity[1], -2.0);
}

TEST_F(RobotBridgeTest, EmptyMotorCommandIsNotPublished)
{
  int count = 0;
  auto sub = node_->create_subscription<sensor_msgs::msg::JointState>(
    "motor_commands", 10, [&](sensor_msgs::msg::JointState::SharedPtr) {count++;});
  uint8_t buf[proto::MAX_FRAME];
  const size_t n = proto::EncodeMotorCommand(nullptr, 0, buf, sizeof(buf));
  WriteBytes(buf, n);
  SpinFor(50);
  EXPECT_EQ(count, 0);
}
```

- [ ] **Step 2: 失敗を確認**

Run: `WS_TEST rabbits_bridge`
Expected: `MotorCommandFramePublishesMotorCommands` が `received == nullptr` で FAIL、`EmptyMotorCommandIsNotPublished` は PASS（まだ何も出ないため。実装後も PASS のまま）

- [ ] **Step 3: 実装**

`Init()` に `motor_command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("motor_commands", 10);`。`OnFrame` の `JOINT_STATE` の分岐をコピーして `MOTOR_COMMAND` の分岐を足す（`DecodeMotorCommand` → `MotorCommandsToMsg` → `name.empty()` なら return → stamp → publish）。未知の関節番号の WARN は `unknown_joint_warned_` を共用する。

- [ ] **Step 4: テストが通ることを確認**

Run: `WS_TEST rabbits_bridge`
Expected: 全テスト PASS

- [ ] **Step 5: README のトピック表に `| 出力 | motor_commands | sensor_msgs/JointState（MOTOR_COMMAND。ファームがモータに出している指令。名前は YAML の joints） |` を足し、ヘッダの冒頭コメントの出力一覧にも足す**

- [ ] **Step 6: Commit**（rabbits_bridge）

```bash
git add include/rabbits_bridge/robot_bridge_node.hpp src/robot_bridge_node.cpp test/test_robot_bridge.cpp README.md
# ユーザーの承認後
git commit -m "MOTOR_COMMAND を motor_commands に発行する"
```

---

### Task 4: rabbits_description に yaml 読み込みライブラリを作り、`leg_azimuth` を yaml に移す

**Files:**
- Create: `rabbits_ws/src/rabbits_description/include/rabbits_description/linkage_params.hpp`
- Create: `rabbits_ws/src/rabbits_description/src/linkage_params.cpp`
- Modify: `rabbits_ws/src/rabbits_description/config/gamma_linkage.yaml`（`linkage.leg_azimuth` を追加）
- Modify: `rabbits_ws/src/rabbits_description/CMakeLists.txt`（`add_library(rabbits_description SHARED …)`、`ament_export_targets`、`ament_export_dependencies(rclcpp rabcl)`、`ament_export_include_directories(include)`、テスト追加）
- Modify: `rabbits_ws/src/rabbits_description/src/linkage_state_publisher.cpp`、`include/rabbits_description/linkage_state_publisher.hpp`（`LoadLinkage` と `leg_radius` / `wheel_radius` / `leg_azimuth` の宣言を関数呼び出しに置き換え。`leg_azimuth` の既定値を消す）
- Modify: `rabbits_ws/src/rabbits_description/test/test_linkage_state_publisher.cpp`（`SetUp` の parameter_overrides に `linkage.leg_azimuth` を足す）
- Test: `rabbits_ws/src/rabbits_description/test/test_linkage_params.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace rabbits_description {
  // gamma_linkage.yaml の linkage.* を ROS パラメータから読む。未宣言なら declare_parameter する。
  // 足りない・型が違う・要素数が違うときは std::invalid_argument（what() にパラメータ名）
  rabcl::LegLinkageConfig LoadLegLinkage(rclcpp::Node & node);
  rabcl::BodyPostureConfig LoadBodyPosture(rclcpp::Node & node);  // linkage + drop_min / drop_max / tilt_radius / leg_azimuth
  struct FootprintParams { float leg_radius; float wheel_radius; double leg_azimuth[4]; };
  FootprintParams LoadFootprintParams(rclcpp::Node & node);  // linkage.leg_radius / wheel_radius / leg_azimuth
  }
  ```
  読むパラメータ名: `linkage.crank_length, crank_angle_zero, coupler_length, bar_length, bar_pivot[2], coupler_pin[2], wheel[2], theta_max, drop_min, drop_max, tilt_radius, leg_radius, wheel_radius, leg_azimuth[4]`（すべて必須）。
- CMake target: `rabbits_description::rabbits_description`（他パッケージは `find_package(rabbits_description)` + `target_link_libraries(x rabbits_description::rabbits_description)`）。

- [ ] **Step 1: `gamma_linkage.yaml` に `leg_azimuth: [-0.7854, 0.7854, -2.3562, 2.3562]   # 各脚の方位角（車体 x から左回り）FR, FL, BR, BL。BodyPosture と接地点の計算が使う` を `linkage:` の下（`tilt_radius` の次）に足す**

- [ ] **Step 2: 失敗するテストを書く**（`test/test_linkage_params.cpp`、新規。`rclcpp::init` はフィクスチャで 1 回）

```cpp
// gamma_linkage.yaml と同じ値を parameter_overrides で渡す補助
rclcpp::NodeOptions GammaOptions();  // crank_length 0.041 … leg_azimuth {-0.7854, 0.7854, -2.3562, 2.3562}

TEST_F(LinkageParamsTest, LoadLegLinkageReadsAllFields)
{
  auto node = std::make_shared<rclcpp::Node>("t", GammaOptions());
  const rabcl::LegLinkageConfig c = rabbits_description::LoadLegLinkage(*node);
  EXPECT_FLOAT_EQ(c.crank_length, 0.041f);
  EXPECT_FLOAT_EQ(c.bar_pivot_x, -0.026f);
  EXPECT_FLOAT_EQ(c.bar_pivot_z, -0.049f);
  EXPECT_FLOAT_EQ(c.wheel_x, 0.0383f);
  EXPECT_FLOAT_EQ(c.theta_max, 1.5707963f);
}

TEST_F(LinkageParamsTest, LoadBodyPostureReadsDropsAndAzimuth)
{
  auto node = std::make_shared<rclcpp::Node>("t", GammaOptions());
  const rabcl::BodyPostureConfig c = rabbits_description::LoadBodyPosture(*node);
  EXPECT_FLOAT_EQ(c.drop_min, 0.06906f);
  EXPECT_FLOAT_EQ(c.drop_max, 0.11527f);
  EXPECT_FLOAT_EQ(c.tilt_radius, 0.164f);
  EXPECT_FLOAT_EQ(c.leg_azimuth[3], 2.3562f);
  EXPECT_FLOAT_EQ(c.linkage.crank_length, 0.041f);
}

TEST_F(LinkageParamsTest, LoadFootprintParamsReadsRadiiAndAzimuth)
{
  auto node = std::make_shared<rclcpp::Node>("t", GammaOptions());
  const auto p = rabbits_description::LoadFootprintParams(*node);
  EXPECT_FLOAT_EQ(p.leg_radius, 0.092f);
  EXPECT_FLOAT_EQ(p.wheel_radius, 0.0375f);
  EXPECT_DOUBLE_EQ(p.leg_azimuth[0], -0.7854);
}

TEST_F(LinkageParamsTest, MissingParameterThrowsWithName)
{
  auto node = std::make_shared<rclcpp::Node>("t");  // 何も渡さない
  try {
    rabbits_description::LoadLegLinkage(*node);
    FAIL() << "expected std::invalid_argument";
  } catch (const std::invalid_argument & e) {
    EXPECT_NE(std::string(e.what()).find("linkage.crank_length"), std::string::npos);
  }
}

TEST_F(LinkageParamsTest, WrongPairSizeThrows)
{
  auto options = GammaOptions();
  options.parameter_overrides().push_back(rclcpp::Parameter("linkage.bar_pivot", std::vector<double>{1.0}));
  // 同名が 2 つあるときは後勝ちにならないので、GammaOptions 側で bar_pivot を除いた版を用意してもよい
  auto node = std::make_shared<rclcpp::Node>("t", options);
  EXPECT_THROW(rabbits_description::LoadLegLinkage(*node), std::invalid_argument);
}

TEST_F(LinkageParamsTest, AzimuthMustHaveFourValues)
{
  // GammaOptions の leg_azimuth を 3 要素にした版
  EXPECT_THROW(rabbits_description::LoadBodyPosture(*node), std::invalid_argument);
}
```

- [ ] **Step 3: 失敗を確認**

Run: `WS_TEST rabbits_description`
Expected: コンパイルエラー（ヘッダが無い）

- [ ] **Step 4: `linkage_params.hpp` / `.cpp` を実装し、CMake でライブラリ化する**

実装の方針: `node.has_parameter(name)` なら `get_parameter`、無ければ `declare_parameter<T>(name)`。`rclcpp::exceptions::ParameterUninitializedException` / `UninitializedStaticallyTypedParameterException` / `InvalidParameterTypeException` を捕まえて `std::invalid_argument("parameter '" + name + "' …")` に変換する（既存の sim の `Require` と同じ 3 種）。2 要素・4 要素の配列は要素数を検査する。

CMake:
```cmake
add_library(rabbits_description SHARED src/linkage_params.cpp)
target_include_directories(rabbits_description PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(rabbits_description rclcpp rabcl)
install(TARGETS rabbits_description EXPORT export_rabbits_description
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_rabbits_description HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rabcl)
ament_export_include_directories(include)
```
ミキサーの実行ファイルとテスト用ライブラリは `target_link_libraries(... rabbits_description)`。`ament_add_gtest(test_linkage_params test/test_linkage_params.cpp)` + `target_link_libraries(test_linkage_params rabbits_description)`。

- [ ] **Step 5: ミキサーを置き換える**

`LinkageStatePublisher` のコンストラクタで `linkage_(rabbits_description::LoadLegLinkage(*this))`、`footprint_(rabbits_description::LoadFootprintParams(*this))`（`FootprintParams footprint_;` を `leg_radius_` / `wheel_radius_` / `leg_azimuth_` の代わりにメンバにする）。`LoadLinkage()` と `LoadPair` を削除。`Footprint()` の中は `footprint_.leg_radius` 等に書き換えるだけ（式は Task 5 で移す）。既存テストの `SetUp` に `rclcpp::Parameter("linkage.drop_min", 0.06906), ("linkage.drop_max", 0.11527), ("linkage.tilt_radius", 0.164), ("linkage.leg_azimuth", std::vector<double>{-0.7854, 0.7854, -2.3562, 2.3562})` を足す（`LoadFootprintParams` は `leg_azimuth` を必須にするため）。

- [ ] **Step 6: テストが通ることを確認**

Run: `WS_TEST rabbits_description`
Expected: `test_linkage_params`、`test_linkage_state_publisher` とも PASS

- [ ] **Step 7: README に「ライブラリ」の節を足す**

内容: `rabbits_description::rabbits_description`（`linkage_params.hpp`: gamma_linkage.yaml の読み込み。使う側は `find_package(rabbits_description)` と `target_link_libraries(... rabbits_description::rabbits_description)`。rabbits_sim と rabbits_gui が使う）。gamma の節の「ミキサーは `base_footprint → base_link` の TF も出す」の文に `leg_azimuth` が yaml の `linkage.leg_azimuth` になったことを足す。

- [ ] **Step 8: Commit**（rabbits_description）

```bash
git add include/rabbits_description/linkage_params.hpp src/linkage_params.cpp test/test_linkage_params.cpp config/gamma_linkage.yaml CMakeLists.txt src/linkage_state_publisher.cpp include/rabbits_description/linkage_state_publisher.hpp test/test_linkage_state_publisher.cpp README.md
# ユーザーの承認後
git commit -m "gamma_linkage.yaml の読み込みをライブラリにし、脚の方位角を yaml に移す"
```

---

### Task 5: rabbits_description に接地点と胴体の置き方のライブラリを作る

**Files:**
- Create: `rabbits_ws/src/rabbits_description/include/rabbits_description/footprint.hpp`
- Create: `rabbits_ws/src/rabbits_description/src/footprint.cpp`
- Modify: `rabbits_ws/src/rabbits_description/CMakeLists.txt`（ライブラリに `src/footprint.cpp` を足す、テスト追加）
- Modify: `rabbits_ws/src/rabbits_description/src/linkage_state_publisher.cpp`（`Footprint()` を関数呼び出しに）
- Test: `rabbits_ws/src/rabbits_description/test/test_footprint.cpp`

**Interfaces:**
- Consumes: Task 4 の `FootprintParams`
- Produces:
  ```cpp
  namespace rabbits_description {
  struct ContactPoints { double p[4][3]; };  // base 座標の接地点（FR, FL, BR, BL）
  // 接地点 = 車輪中心の真下 wheel_radius。半径 leg_radius + pose.wheel_x、方位 leg_azimuth[i]、z = −wheel_drop − wheel_radius
  ContactPoints ContactPointsOf(const rabcl::LegPose pose[4], const FootprintParams & params);
  // 4 輪接地の平面: 対角線 (p0−p3)×(p1−p2) を上向きに揃えた法線、4 点平均から法線方向に測った高さ。
  // quat_xyzw は footprint 基準の base の姿勢（yaw なし: footprint の x は base の x を地面に投影した向き）
  void PlaneFootprint(const ContactPoints & c, double quat_xyzw[4], double & height);
  // 与えた回転 R（footprint 基準の base、xyzw）で最も低い接地点が z = 0 に乗る高さ = −min_i (R·p_i).z
  double LowestWheelHeight(const ContactPoints & c, const double quat_xyzw[4]);
  }
  ```

- [ ] **Step 1: 失敗するテストを書く**（`test/test_footprint.cpp`、新規。tf2 の `Quaternion` / `Matrix3x3` で結果を読む）

```cpp
namespace {
rabbits_description::FootprintParams Params()
{
  return {0.092f, 0.0375f, {-M_PI / 4, M_PI / 4, -3 * M_PI / 4, 3 * M_PI / 4}};
}
rabcl::LegPose Pose(float drop) { rabcl::LegPose p = {}; p.wheel_x = 0.04f; p.wheel_drop = drop; return p; }
void Rpy(const double q[4], double & r, double & p, double & y)
{ tf2::Matrix3x3(tf2::Quaternion(q[0], q[1], q[2], q[3])).getRPY(r, p, y); }
}

TEST(Footprint, ContactPointsUseRadiusAzimuthAndDrop)
{
  const rabcl::LegPose pose[4] = {Pose(0.1f), Pose(0.1f), Pose(0.1f), Pose(0.1f)};
  const auto c = rabbits_description::ContactPointsOf(pose, Params());
  const double r = 0.092 + 0.04;
  EXPECT_NEAR(c.p[0][0], r * std::cos(-M_PI / 4), 1e-9);
  EXPECT_NEAR(c.p[0][1], r * std::sin(-M_PI / 4), 1e-9);
  EXPECT_NEAR(c.p[0][2], -0.1 - 0.0375, 1e-6);
  EXPECT_NEAR(c.p[1][1], r * std::sin(M_PI / 4), 1e-9);
}

TEST(Footprint, PlaneIsLevelWhenDropsAreEqual)
{
  const rabcl::LegPose pose[4] = {Pose(0.1f), Pose(0.1f), Pose(0.1f), Pose(0.1f)};
  const auto c = rabbits_description::ContactPointsOf(pose, Params());
  double q[4]; double h;
  rabbits_description::PlaneFootprint(c, q, h);
  double r, p, y; Rpy(q, r, p, y);
  EXPECT_NEAR(r, 0.0, 1e-9); EXPECT_NEAR(p, 0.0, 1e-9); EXPECT_NEAR(y, 0.0, 1e-9);
  EXPECT_NEAR(h, 0.1 + 0.0375, 1e-6);
}

TEST(Footprint, PlanePitchesFrontDownWhenFrontDropsAreSmaller)
{
  const rabcl::LegPose pose[4] = {Pose(0.08f), Pose(0.08f), Pose(0.12f), Pose(0.12f)};
  const auto c = rabbits_description::ContactPointsOf(pose, Params());
  double q[4]; double h;
  rabbits_description::PlaneFootprint(c, q, h);
  double r, p, y; Rpy(q, r, p, y);
  EXPECT_GT(p, 0.01);            // REP-103: ピッチ正 = 前が下がる
  EXPECT_NEAR(r, 0.0, 1e-9);
}

TEST(Footprint, PlaneRollsRightDownWhenRightDropsAreSmaller)
{
  const rabcl::LegPose pose[4] = {Pose(0.08f), Pose(0.12f), Pose(0.08f), Pose(0.12f)};
  const auto c = rabbits_description::ContactPointsOf(pose, Params());
  double q[4]; double h;
  rabbits_description::PlaneFootprint(c, q, h);
  double r, p, y; Rpy(q, r, p, y);
  EXPECT_GT(r, 0.01);            // ロール正 = 右が下がる
}

TEST(Footprint, LowestWheelHeightPutsLowestContactOnGround)
{
  const rabcl::LegPose pose[4] = {Pose(0.08f), Pose(0.12f), Pose(0.10f), Pose(0.10f)};
  const auto c = rabbits_description::ContactPointsOf(pose, Params());
  tf2::Quaternion q; q.setRPY(0.1, -0.05, 0.0);
  const double qa[4] = {q.x(), q.y(), q.z(), q.w()};
  const double h = rabbits_description::LowestWheelHeight(c, qa);
  const tf2::Matrix3x3 R(q);
  double min_z = 1e9;
  for (int i = 0; i < 4; ++i) {
    const tf2::Vector3 v = R * tf2::Vector3(c.p[i][0], c.p[i][1], c.p[i][2]);
    min_z = std::min(min_z, v.z() + h);
    EXPECT_GE(v.z() + h, -1e-9);
  }
  EXPECT_NEAR(min_z, 0.0, 1e-9);
}

TEST(Footprint, LowestWheelHeightEqualsPlaneHeightWhenLevel)
{
  const rabcl::LegPose pose[4] = {Pose(0.1f), Pose(0.1f), Pose(0.1f), Pose(0.1f)};
  const auto c = rabbits_description::ContactPointsOf(pose, Params());
  double q[4]; double h;
  rabbits_description::PlaneFootprint(c, q, h);
  EXPECT_NEAR(rabbits_description::LowestWheelHeight(c, q), h, 1e-9);
}
```

- [ ] **Step 2: 失敗を確認**

Run: `WS_TEST rabbits_description`
Expected: コンパイルエラー（`footprint.hpp` が無い）

- [ ] **Step 3: 実装**。`PlaneFootprint` は今の `LinkageStatePublisher::Footprint()` の法線・高さ・回転行列 → クォータニオンの部分をそのまま移す。`LowestWheelHeight` は `tf2::Matrix3x3` で回して最小 z を取る。ライブラリの CMake に `src/footprint.cpp` を足し、`ament_target_dependencies` に `tf2` を足す（`ament_export_dependencies` にも）。

- [ ] **Step 4: ミキサーの `Footprint()` を `ContactPointsOf` → `PlaneFootprint` の呼び出しに置き換える**（戻り値の `TransformStamped` の組み立てだけ残す）

- [ ] **Step 5: テストが通ることを確認**

Run: `WS_TEST rabbits_description`
Expected: `test_footprint`、`test_linkage_state_publisher`（既存の Footprint 系 4 本を含む）PASS

- [ ] **Step 6: README の「ライブラリ」の節に `footprint.hpp` を足す**

- [ ] **Step 7: Commit**（rabbits_description）

```bash
git add include/rabbits_description/footprint.hpp src/footprint.cpp test/test_footprint.cpp CMakeLists.txt src/linkage_state_publisher.cpp README.md
# ユーザーの承認後
git commit -m "接地点と胴体の置き方の計算をライブラリに切り出す"
```

---

### Task 6: ミキサーが無い首関節を 0 で埋める

**Files:**
- Modify: `rabbits_ws/src/rabbits_description/src/linkage_state_publisher.cpp`、`include/rabbits_description/linkage_state_publisher.hpp`
- Modify: `rabbits_ws/src/rabbits_description/README.md`
- Test: `rabbits_ws/src/rabbits_description/test/test_linkage_state_publisher.cpp`

**Interfaces:**
- Produces: パラメータ `fill_zero_joints`（`string[]`、既定 `{"yaw_joint", "pitch_joint", "roll_joint"}`）。入力に無い名前を `position` 0 で出力に加える（入力に `velocity` / `effort` があればそれも 0）。

- [ ] **Step 1: 失敗するテストを書く**（既存フィクスチャを使う）

```cpp
TEST_F(LinkageStatePublisherTest, FillsMissingNeckJointsWithZero)
{
  JointState in = LegMsg(0.5f, 0.5f, 0.5f, 0.5f);  // yaw_joint は入っている、pitch / roll は無い
  Feed(in);
  ASSERT_FALSE(received_.empty());
  const JointState & out = received_.back();
  auto idx = [&](const std::string & n) {
      return std::find(out.name.begin(), out.name.end(), n) - out.name.begin();
    };
  ASSERT_LT(idx("pitch_joint"), static_cast<long>(out.name.size()));
  ASSERT_LT(idx("roll_joint"), static_cast<long>(out.name.size()));
  EXPECT_DOUBLE_EQ(out.position[idx("pitch_joint")], 0.0);
  EXPECT_DOUBLE_EQ(out.velocity[idx("roll_joint")], 0.0);
  EXPECT_EQ(out.name.size(), out.velocity.size());
}

TEST_F(LinkageStatePublisherTest, DoesNotDuplicateJointsPresentInInput)
{
  JointState in = LegMsg(0.5f, 0.5f, 0.5f, 0.5f);  // yaw_joint = 0.7 入り
  Feed(in);
  const JointState & out = received_.back();
  EXPECT_EQ(std::count(out.name.begin(), out.name.end(), "yaw_joint"), 1);
  const auto i = std::find(out.name.begin(), out.name.end(), "yaw_joint") - out.name.begin();
  EXPECT_DOUBLE_EQ(out.position[i], 0.7);
}
```

- [ ] **Step 2: 失敗を確認**

Run: `WS_TEST rabbits_description`
Expected: `FillsMissingNeckJointsWithZero` が `pitch_joint` 無しで FAIL、`DoesNotDuplicateJointsPresentInInput` は PASS

- [ ] **Step 3: 実装**。`fill_zero_joints_` を `declare_parameter` で読み、`JointStateCB` で派生関節を足す前に「`msg->name` に無い名前」を 0 で足す。

- [ ] **Step 4: テストが通ることを確認**

Run: `WS_TEST rabbits_description`
Expected: 全テスト PASS

- [ ] **Step 5: README の gamma の節のミキサーの説明に `fill_zero_joints`（首のモータが未接続でも TF の鎖（imu_link, camera_link）が切れないように 0 で埋める。既定は首 3 関節）を足す**

- [ ] **Step 6: Commit**（rabbits_description）

```bash
git add src/linkage_state_publisher.cpp include/rabbits_description/linkage_state_publisher.hpp test/test_linkage_state_publisher.cpp README.md
# ユーザーの承認後
git commit -m "ミキサーが無い首関節を 0 で埋めて TF の鎖を保つ"
```

---

### Task 7: rabbits_sim の yaml 読み込みを description の関数に置き換える

**Files:**
- Modify: `rabbits_ws/src/rabbits_sim/src/gamma_fake_node.cpp`（`LoadConfig` の `linkage.*` と `leg.azimuth` の部分）
- Modify: `rabbits_ws/src/rabbits_sim/config/gamma.yaml`（`leg.azimuth` を削除、コメント更新）
- Modify: `rabbits_ws/src/rabbits_sim/package.xml`（`<depend>rabbits_description</depend>`）、`.repos`（rabbits_description を追加）、`CMakeLists.txt`（`find_package(rabbits_description REQUIRED)`、`gamma_fake_node` に `rabbits_description::rabbits_description` をリンク）
- Modify: `rabbits_ws/src/rabbits_sim/README.md`（`config/gamma.yaml` の説明、「脚の方位角は gamma_linkage.yaml」）

**Interfaces:**
- Consumes: Task 4 の `rabbits_description::LoadBodyPosture(rclcpp::Node &)`

- [ ] **Step 1: `LoadConfig` で `c.posture = rabbits_description::LoadBodyPosture(*this);` に置き換え、`std::invalid_argument` を捕まえて `RCLCPP_ERROR(get_logger(), "%s (pass rabbits_description config/gamma_linkage.yaml)", e.what())` → `ok = false`。`linkage.*` と `leg.azimuth` の `Require` 行を削除。`RequirePair` が他で使われていなければ削除。**

- [ ] **Step 2: `config/gamma.yaml` から `leg.azimuth` を消し、冒頭コメントに「脚の方位角は rabbits_description の gamma_linkage.yaml（linkage.leg_azimuth）」を足す。package.xml / .repos / CMake を更新。**

- [ ] **Step 3: ビルドとテスト**

Run: `WS_TEST rabbits_sim`
Expected: 全テスト PASS（`test_gamma_model` は `GammaConfig` を直接作るので影響なし）

- [ ] **Step 4: 偽ファームが起動することを確認**（launch は gamma_linkage.yaml を渡している）

Run（コンテナ内）: `timeout 5 ros2 launch rabbits_sim gamma_fake.launch.py config:=$(ros2 pkg prefix rabbits_sim)/share/rabbits_sim/config/gamma.yaml` は linkage を渡さないので失敗するはず。代わりに `timeout 5 ros2 run rabbits_sim gamma_fake_node --ros-args --params-file $(ros2 pkg prefix rabbits_sim)/share/rabbits_sim/config/gamma.yaml --params-file $(ros2 pkg prefix rabbits_description)/share/rabbits_description/config/gamma_linkage.yaml`
Expected: `fake gamma on /dev/pts/…` のログが出て、パラメータ不足のエラーが出ない

- [ ] **Step 5: `launch/gamma_fake.launch.py` にも gamma_linkage.yaml を渡す**（bringup の `gamma_sim.launch.py` はすでに渡している。単体 launch だけが渡していないなら `parameters` に追加）

- [ ] **Step 6: Commit**（rabbits_sim）

```bash
git add src/gamma_fake_node.cpp config/gamma.yaml package.xml .repos CMakeLists.txt README.md launch/gamma_fake.launch.py
# ユーザーの承認後
git commit -m "脚リンクの寸法の読み込みを rabbits_description の関数に置き換える"
```

---

### Task 8: 偽ファームが `MOTOR_COMMAND` を返す

**Files:**
- Modify: `rabbits_ws/src/rabbits_sim/include/rabbits_sim/robot_model.hpp`（純粋仮想 `GetMotorCommands`）
- Modify: `rabbits_ws/src/rabbits_sim/include/rabbits_sim/gamma_model.hpp`、`src/gamma_model.cpp`
- Modify: `rabbits_ws/src/rabbits_sim/src/fake_firmware.cpp`（`Tick` で `JOINT_STATE` の次に `MOTOR_COMMAND`）
- Modify: `rabbits_ws/src/rabbits_sim/README.md`（挙動の段落に 1 文）
- Test: `rabbits_ws/src/rabbits_sim/test/test_gamma_model.cpp`、`test/test_fake_firmware.cpp`（`RecordingModel` に実装を足す）

**Interfaces:**
- Consumes: Task 1 の `MotorCommand` / `EncodeMotorCommand` / `MAX_MOTOR_COMMANDS`
- Produces:
  ```cpp
  // RobotModel: 直前の Update() で「モータに指令を送った」関節だけを out に書き、個数を返す（最大 MAX_MOTOR_COMMANDS）
  virtual uint8_t GetMotorCommands(rabcl::protocol::MotorCommand * out) const = 0;
  ```
  GammaModel の中身: 脚 = BODY_POSE を一度でも受けていれば `position = legs_[i].ramped_target()`、車輪 = 車輪のフィードバック相当は常にあるので常に `velocity = velocity_[WHEEL_*]`、首 Yaw = `yaw_cmd_present_` なら `position = angle_[YAW]` の目標（Gimbal の出力）、Pitch / Roll = `follow_neck_pitch_roll` のときだけ `position = neck_cmd_`。`effort` は 0。

- [ ] **Step 1: 失敗するテストを書く**（`test_gamma_model.cpp`。既存フィクスチャの `model_`、`Step(dt)` 等の補助に合わせる）

```cpp
TEST_F(GammaModelTest, MotorCommandsExcludeLegsBeforeBodyPose)
{
  model_.Update(0.0, 0.0);
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  const uint8_t n = model_.GetMotorCommands(cmds);
  for (uint8_t i = 0; i < n; ++i) {
    EXPECT_LT(cmds[i].id, GammaModel::LEG_FR);  // 脚は入らない
    EXPECT_NE(cmds[i].id, GammaModel::YAW);     // Yaw の指令も未受信
  }
  EXPECT_EQ(n, 4);  // 車輪 4 つだけ
}

TEST_F(GammaModelTest, MotorCommandsCarryRampedLegTarget)
{
  model_.SetBodyPose({1.0f, 0.0f, 0.0f});
  model_.OnCommandReceived(0.0);
  model_.Update(0.01, 0.01);  // ランプの 1 ステップ
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  const uint8_t n = model_.GetMotorCommands(cmds);
  bool found = false;
  for (uint8_t i = 0; i < n; ++i) {
    if (cmds[i].id == GammaModel::LEG_FR) {
      found = true;
      EXPECT_FLOAT_EQ(cmds[i].position, model_.joint_angle(GammaModel::LEG_FR));  // 偽ファームのモータは即応答 = ランプ後の目標と同じ
      EXPECT_GT(cmds[i].position, 0.0f);
      EXPECT_FLOAT_EQ(cmds[i].velocity, 0.0f);
    }
  }
  EXPECT_TRUE(found);
}

TEST_F(GammaModelTest, MotorCommandsCarryWheelVelocity)
{
  model_.SetChassisVel({0.5f, 0.0f, 0.0f});
  model_.OnCommandReceived(0.0);
  model_.Update(0.01, 0.01);
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  const uint8_t n = model_.GetMotorCommands(cmds);
  for (uint8_t i = 0; i < n; ++i) {
    if (cmds[i].id == GammaModel::WHEEL_FR) {
      EXPECT_FLOAT_EQ(cmds[i].position, 0.0f);
      EXPECT_NE(cmds[i].velocity, 0.0f);
    }
  }
}
```

`test_fake_firmware.cpp`:
```cpp
TEST_F(FakeFirmwareTest, TickEmitsMotorCommands)
{
  const Frames frames = Tick(0.0);
  ASSERT_EQ(Count(frames, proto::Type::MOTOR_COMMAND), 1);
  for (const auto & f : frames) {
    if (f.first != proto::Type::MOTOR_COMMAND) {continue;}
    proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
    uint8_t count = 0;
    ASSERT_TRUE(proto::DecodeMotorCommand(
        f.second.data(), static_cast<uint8_t>(f.second.size()), cmds, proto::MAX_MOTOR_COMMANDS, count));
    ASSERT_EQ(count, 2);           // RecordingModel は id 0 と 2 を返すようにする
    EXPECT_EQ(cmds[1].id, 2);
    EXPECT_FLOAT_EQ(cmds[1].position, 0.3f);
  }
}
```
（`RecordingModel::GetMotorCommands` は `{0, 0.1f, 0, 0}, {2, 0.3f, 0, 0}` の 2 つを返す）

- [ ] **Step 2: 失敗を確認**

Run: `WS_TEST rabbits_sim`
Expected: コンパイルエラー（`GetMotorCommands` が無い）

- [ ] **Step 3: 実装**。`GammaModel` に `bool leg_commanded_`（= `body_pose_present_`）、`target_[JOINT_COUNT]` を `Update` で埋める（脚 `legs_[i].ramped_target()`、Yaw は `gimbal_.Solve(...).yaw`、車輪 `omega`）。`GetMotorCommands` はそれを条件つきで詰める。`FakeFirmware::Tick` は `JOINT_STATE` の後に `model_.GetMotorCommands(cmds)` → `n > 0` なら `EncodeMotorCommand`。

- [ ] **Step 4: テストが通ることを確認**

Run: `WS_TEST rabbits_sim`
Expected: 全テスト PASS

- [ ] **Step 5: README の挙動の段落に「`MOTOR_COMMAND`（モータへの指令）も返す。脚は BODY_POSE を受けてから、首 Yaw は JOINT_CMD を受けてから、車輪は常に」を足す**

- [ ] **Step 6: Commit**（rabbits_sim）

```bash
git add include/rabbits_sim/robot_model.hpp include/rabbits_sim/gamma_model.hpp src/gamma_model.cpp src/fake_firmware.cpp test/test_gamma_model.cpp test/test_fake_firmware.cpp README.md
# ユーザーの承認後
git commit -m "偽ファームが MOTOR_COMMAND を返す"
```

---

### Task 9: rabbits_gui リポジトリを作る（骨組み）

**Files:**
- Create: `rabbits_ws/src/rabbits_gui/README.md`、`package.xml`、`CMakeLists.txt`、`.repos`、`.github/workflows/ci.yml`、`LICENSE`（MIT、description と同じ）
- Existing: `docs/superpowers/specs/2026-11-01-rviz-command-actual-design.md`、`docs/superpowers/plans/2026-11-01-rviz-command-actual.md`（すでにある）

**Interfaces:**
- Produces: パッケージ `rabbits_gui`（ament_cmake）。depend: `rclcpp sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs rabcl rabbits_description`、exec: `ros2launch robot_state_publisher rviz2 xacro`、test: `ament_lint_auto ament_lint_common ament_cmake_gtest`。

- [ ] **Step 1: GitHub にリポジトリを作る**: `gh repo create rabbits-robotics/rabbits_gui --public --description "操作者が見るための道具（rviz の補助ノードと設定、将来の GUI）"`（ユーザーの承認後）

- [ ] **Step 2: initial commit**（ルール: 「# rabbits_gui」1 行の README.md だけ）

```bash
cd rabbits_ws/src/rabbits_gui && git init -b main && printf '# rabbits_gui\n' > README.md && git add README.md
# ユーザーの承認後
git commit -m "initial commit" && git remote add origin git@github.com:rabbits-robotics/rabbits_gui.git
```
（docs/ はこの時点では未追跡のまま）

- [ ] **Step 3: 骨組みを書く**。`package.xml` は description のものを雛形に（description を `<depend>`、`joint_state_publisher_gui` は不要）。`CMakeLists.txt` は description と同じ構成で、まず `install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME}/)` と lint の `BUILD_TESTING` だけ（ノードは Task 10 で足す）。空の `launch/` `config/` `rviz/` は install が失敗するので `.gitkeep` でなく Task 10/11 で足す（それまで `install(DIRECTORY …)` はコメントアウトしない: ディレクトリが無いと CMake が失敗するため、この Step では `install` 行を書かず Task 11 で足す）。`.repos` は rabcl と rabbits_description（https URL、description の `.repos` と同じ形）。`ci.yml` は description のものをコピーして `rabbits_description` → `rabbits_gui` に置換。README は 1 行目 `# rabbits_gui`、2 行目に CI バッジ、「操作者が見るための道具。今は gamma の rviz 表示（Command / Actual の 2 体）」と、Task 11 の使い方の節の見出しだけ。

- [ ] **Step 4: ビルドが通ることを確認**

Run: `WS_TEST rabbits_gui`
Expected: ビルド成功、lint PASS（テストは 0 本）

- [ ] **Step 5: Commit**（rabbits_gui）

```bash
git add README.md package.xml CMakeLists.txt .repos .github/workflows/ci.yml LICENSE docs/
# ユーザーの承認後
git commit -m "パッケージの骨組みと設計書・計画を追加する"
```

---

### Task 10: `imu_footprint_node`

**Files:**
- Create: `rabbits_ws/src/rabbits_gui/include/rabbits_gui/imu_footprint_node.hpp`
- Create: `rabbits_ws/src/rabbits_gui/src/imu_footprint_node.cpp`
- Create: `rabbits_ws/src/rabbits_gui/config/gamma.yaml`
- Modify: `rabbits_ws/src/rabbits_gui/CMakeLists.txt`（実行ファイル、テスト用 STATIC ライブラリ `RABBITS_GUI_EXCLUDE_MAIN`、gtest）
- Test: `rabbits_ws/src/rabbits_gui/test/test_imu_footprint_node.cpp`

**Interfaces:**
- Consumes: Task 4 `LoadLegLinkage` / `LoadFootprintParams`、Task 5 `ContactPointsOf` / `PlaneFootprint` / `LowestWheelHeight`
- Produces:
  ```cpp
  class ImuFootprintNode : public rclcpp::Node
  {
  public:
    enum class Source { IMU, LEGS };
    explicit ImuFootprintNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    // imu/data を受けたとき（時刻は now_s [s]。テストから直接呼ぶ）
    void OnImu(const sensor_msgs::msg::Imu & msg, double now_s);
    // joint_states を受けたとき。base_to_imu = actual/base_link → actual/imu_link の回転（TF から。取れなければ単位）。
    // 戻り値は base_footprint → base_frame の TF（stamp は msg の stamp）
    geometry_msgs::msg::TransformStamped Compute(
      const sensor_msgs::msg::JointState & msg, const tf2::Quaternion & base_to_imu, double now_s);
    Source last_source() const;  // 直前の Compute が使った出どころ
  };
  ```
  パラメータ: `leg_joints`（既定 = 脚 4 本の名前、FR, FL, BR, BL）、`attitude_source`（`auto` | `imu` | `legs`、既定 `auto`）、`height_mode`（`lowest_wheel` | `plane`、既定 `lowest_wheel`）、`imu_timeout`（既定 0.5）、`footprint_frame`（`base_footprint`）、`base_frame`（`actual/base_link`）、`imu_frame`（`actual/imu_link`）、`linkage.*`（description の yaml）。
  購読: `imu/data`、`joint_states`。発行: TF（`tf2_ros::TransformBroadcaster`）。`joint_states` のコールバックは `tf2_ros::Buffer::lookupTransform(base_frame, imu_frame, tf2::TimePointZero)` で回転を取り、失敗したら単位行列（WARN 1 回）。

- [ ] **Step 1: 失敗するテストを書く**（フィクスチャは description の `LinkageStatePublisherTest` と同じ形: `rclcpp::init` を suite で 1 回、`SetUp` で gamma の `linkage.*` 全部 + `linkage.leg_azimuth` を parameter_overrides で渡す）

```cpp
namespace {
sensor_msgs::msg::JointState Legs(float fr, float fl, float br, float bl)
{
  sensor_msgs::msg::JointState m;
  m.header.stamp.sec = 5;
  m.name = {"right_front_leg_joint", "left_front_leg_joint", "right_back_leg_joint", "left_back_leg_joint"};
  m.position = {fr, fl, br, bl};
  return m;
}
sensor_msgs::msg::Imu ImuRpy(double r, double p, double y)
{
  sensor_msgs::msg::Imu m;
  tf2::Quaternion q; q.setRPY(r, p, y);
  m.orientation = tf2::toMsg(q);
  return m;
}
void Rpy(const geometry_msgs::msg::TransformStamped & t, double & r, double & p, double & y)
{
  tf2::Quaternion q; tf2::fromMsg(t.transform.rotation, q);
  tf2::Matrix3x3(q).getRPY(r, p, y);
}
const tf2::Quaternion IDENTITY(0, 0, 0, 1);
}

TEST_F(ImuFootprintNodeTest, ImuRollBecomesBodyRollWithoutYaw)
{
  node_->OnImu(ImuRpy(0.1, 0.0, 1.0), 0.0);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.01);
  double r, p, y; Rpy(t, r, p, y);
  EXPECT_NEAR(r, 0.1, 1e-6); EXPECT_NEAR(p, 0.0, 1e-6); EXPECT_NEAR(y, 0.0, 1e-9);
  EXPECT_EQ(t.header.frame_id, "base_footprint");
  EXPECT_EQ(t.child_frame_id, "actual/base_link");
  EXPECT_EQ(t.header.stamp.sec, 5);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::IMU);
}

TEST_F(ImuFootprintNodeTest, NeckYaw90TurnsImuPitchIntoBodyRoll)
{
  tf2::Quaternion neck; neck.setRPY(0.0, 0.0, M_PI / 2);  // base → imu が z 軸 90°
  // IMU（カメラ座標）でピッチ 0.1 = 世界では base のロール方向
  tf2::Quaternion imu_in_imu; imu_in_imu.setRPY(0.0, 0.1, 0.0);
  sensor_msgs::msg::Imu m; m.orientation = tf2::toMsg(neck * imu_in_imu);  // R_world_imu = R_world_base(=単位) · R_base_imu · (傾き)
  node_->OnImu(m, 0.0);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), neck, 0.01);
  double r, p, y; Rpy(t, r, p, y);
  // 期待: R_world_base = R_world_imu · R_base_imu⁻¹ = neck · tilt · neck⁻¹ → base のロール/ピッチに回る
  EXPECT_NEAR(std::hypot(r, p), 0.1, 1e-6);
  EXPECT_NEAR(y, 0.0, 1e-9);
}

TEST_F(ImuFootprintNodeTest, LowestWheelTouchesGroundWhenTilted)
{
  node_->OnImu(ImuRpy(0.1, -0.05, 0.0), 0.0);
  const auto t = node_->Compute(Legs(0.3f, 0.9f, 0.6f, 0.6f), IDENTITY, 0.01);
  // Compute と同じ接地点を description の関数で作り直し、回して最小 z が 0 になることを確認
  // （LegLinkage::Forward → ContactPointsOf → 回転 + translation.z）
  EXPECT_NEAR(min_z_after_transform, 0.0, 1e-6);
  EXPECT_GT(max_z_after_transform, 1e-3);
}

TEST_F(ImuFootprintNodeTest, FallsBackToLegsWhenImuTimesOut)
{
  node_->OnImu(ImuRpy(0.1, 0.0, 0.0), 0.0);
  node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.4);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::IMU);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.6);  // 0.5 s 超
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::LEGS);
  double r, p, y; Rpy(t, r, p, y);
  EXPECT_NEAR(r, 0.0, 1e-9);  // 脚が揃っているので水平
  node_->OnImu(ImuRpy(0.1, 0.0, 0.0), 0.7);
  node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.71);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::IMU);
}

TEST_F(ImuFootprintNodeTest, LegsModeMatchesPlaneFootprint)
{
  // attitude_source: legs, height_mode: plane で作ったノード
  const auto t = legs_node_->Compute(Legs(0.3f, 0.3f, 0.9f, 0.9f), IDENTITY, 0.0);
  double r, p, y; Rpy(t, r, p, y);
  EXPECT_GT(p, 0.01);  // 前脚が浅い = 前下がり（ミキサーと同じ向き）
  EXPECT_EQ(legs_node_->last_source(), ImuFootprintNode::Source::LEGS);
}

TEST_F(ImuFootprintNodeTest, ZeroQuaternionFallsBackToLegs)
{
  sensor_msgs::msg::Imu m;  // orientation = (0,0,0,0)
  node_->OnImu(m, 0.0);
  const auto t = node_->Compute(Legs(0.8f, 0.8f, 0.8f, 0.8f), IDENTITY, 0.01);
  EXPECT_EQ(node_->last_source(), ImuFootprintNode::Source::LEGS);
  EXPECT_FALSE(std::isnan(t.transform.rotation.w));
  EXPECT_FALSE(std::isnan(t.transform.translation.z));
}

TEST_F(ImuFootprintNodeTest, KeepsLastLegPoseWhenLegsAbsent)
{
  const auto t1 = node_->Compute(Legs(0.3f, 0.3f, 0.9f, 0.9f), IDENTITY, 0.0);
  sensor_msgs::msg::JointState wheels_only;
  wheels_only.name = {"right_front_wheel_joint"};
  wheels_only.position = {1.0};
  const auto t2 = node_->Compute(wheels_only, IDENTITY, 0.01);
  EXPECT_DOUBLE_EQ(t2.transform.translation.z, t1.transform.translation.z);
  EXPECT_DOUBLE_EQ(t2.transform.rotation.x, t1.transform.rotation.x);
}
```

- [ ] **Step 2: 失敗を確認**

Run: `WS_TEST rabbits_gui`
Expected: コンパイルエラー（ヘッダが無い）

- [ ] **Step 3: 実装**

`Compute` の手順（設計書 10.1）: 脚のモータ角を `leg_joints_` の名前で拾い `LegLinkage::Forward`（解けなければ前の値）→ `ContactPointsOf` → 回転 `R`: `attitude_source` と IMU の鮮度（`now_s - last_imu_s_ <= imu_timeout`、かつ四元数のノルムが 0.5 以上）で IMU / LEGS を選び、IMU なら `tf2::Quaternion q = imu_world * base_to_imu.inverse()` → `getRPY` → `setRPY(r, p, 0)`、LEGS なら `PlaneFootprint` の回転 → 高さ: `lowest_wheel` なら `LowestWheelHeight`、`plane` なら `PlaneFootprint` の高さ → `TransformStamped`。出どころが変わったら `RCLCPP_INFO` 1 回。

`config/gamma.yaml`（設計書 10.2 の内容。`leg_joints` を含む）。CMake: `add_executable(imu_footprint_node src/imu_footprint_node.cpp)` + `ament_target_dependencies(... rclcpp sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs rabcl)` + `target_link_libraries(imu_footprint_node rabbits_description::rabbits_description)`。テスト用に `add_library(imu_footprint_node_lib STATIC …)` + `target_compile_definitions(... PRIVATE RABBITS_GUI_EXCLUDE_MAIN)`（description と同じ）。`install(DIRECTORY config DESTINATION share/${PROJECT_NAME}/)`。

- [ ] **Step 4: テストが通ることを確認**

Run: `WS_TEST rabbits_gui`
Expected: `test_imu_footprint_node` 全 7 本 PASS、lint PASS

- [ ] **Step 5: Commit**（rabbits_gui）

```bash
git add include/rabbits_gui/imu_footprint_node.hpp src/imu_footprint_node.cpp test/test_imu_footprint_node.cpp config/gamma.yaml CMakeLists.txt
# ユーザーの承認後
git commit -m "IMU の傾きで Actual の胴体を置く imu_footprint_node を追加する"
```

---

### Task 11: rabbits_gui の launch と rviz 設定

**Files:**
- Create: `rabbits_ws/src/rabbits_gui/launch/gamma_rviz.launch.py`
- Create: `rabbits_ws/src/rabbits_gui/rviz/gamma.rviz`（bringup の `rviz/gamma.rviz` をコピーして直す）
- Modify: `rabbits_ws/src/rabbits_gui/CMakeLists.txt`（`install(DIRECTORY launch rviz …)`）、`README.md`（使い方）

**Interfaces:**
- Consumes: description の `linkage_state_publisher`（パラメータ `base_frame`、`publish_footprint`、`fill_zero_joints`、トピック `motor_joint_states` → `joint_states`）、Task 10 の `imu_footprint_node`
- Produces: `gamma_rviz.launch.py`（引数 `rviz`（既定 `true`）、`rviz_config`）。bringup から include される。前提: `/motor_joint_states`（Actual）と `/motor_commands`（Command）と `/imu/data` が外から来る。

- [ ] **Step 1: launch を書く**（設計書 10.3 の表のとおり）

- `robot_description` は bringup の `gamma.launch.py` と同じ `Command([FindExecutable(name='xacro'), ' ', xacro_path])`。
- `command` 名前空間: `linkage_state_publisher`（`parameters=[linkage_config, {'base_frame': 'command/base_link', 'publish_footprint': True}]`、`remappings=[('motor_joint_states', '/motor_commands')]`）と `robot_state_publisher`（`{'robot_description': …, 'frame_prefix': 'command/'}`）。
- `actual` 名前空間: 同じ 2 つを `base_frame: actual/base_link`、`publish_footprint: False`、`remappings=[('motor_joint_states', '/motor_joint_states')]`、`frame_prefix: actual/`。
- 名前空間なし: `imu_footprint_node`（`parameters=[gui_config, linkage_config]`、`remappings=[('imu/data', '/imu/data'), ('joint_states', '/actual/joint_states')]`）と `rviz2`（`condition=IfCondition(rviz)`）。
- 名前空間は `GroupAction([PushRosNamespace('command'), …])` で付ける。

- [ ] **Step 2: rviz 設定**。bringup の `gamma.rviz` をコピーし、RobotModel を 2 つにする: Name `Command`（`Description Topic: /command/robot_description`、`TF Prefix: command`、`Alpha: 1`）、Name `Actual`（`/actual/robot_description`、`TF Prefix: actual`、`Alpha: 0.5`）。Links の個別エントリ（長い一覧）は削ってよい（rviz が再生成する）。Fixed Frame `base_footprint`。

- [ ] **Step 3: CMake に `install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME}/)` を足し、ビルド**

Run: `WS_TEST rabbits_gui`
Expected: ビルド・lint PASS（launch は `ament_lint` の flake8 / pep257 の対象）

- [ ] **Step 4: 偽ファームで通しの確認**（コンテナ内、画面が無ければ `rviz:=false`。bringup の差し替え前なので手で 3 つ起動する）

```bash
# 端末 1: 偽ファーム + bridge（bringup の gamma_sim.launch.py は rviz 周りも起動するので rviz:=false で）
ros2 launch rabbits_bringup gamma_sim.launch.py input:=none rviz:=false
# 端末 2: bridge の joint_states → motor_joint_states のリマップは gamma_sim.launch.py がやっている
ros2 launch rabbits_gui gamma_rviz.launch.py rviz:=false
# 端末 3
ros2 topic hz /motor_commands            # 100 Hz
ros2 topic hz /command/joint_states      # 100 Hz、名前に *_bar_joint と pitch_joint が入る
ros2 run tf2_ros tf2_echo base_footprint actual/base_link   # 出る（IMU 無し → legs）
ros2 run tf2_ros tf2_echo base_footprint command/base_link  # 出る
ros2 run tf2_ros tf2_echo actual/base_link actual/imu_link  # 出る（首 0 埋めで鎖がつながる）
ros2 topic pub -r 10 /reference_command rabbits_msgs/msg/ReferenceCommand "{body_height: 1.0, mode_name: [stabilize], mode_value: [1]}"
ros2 topic echo /motor_commands --once   # 脚の position が 0 から上がる
```
Expected: 上のとおり。端末 1 の bridge はまだ `/joint_states` を `motor_joint_states` に出しているが、`gamma_sim.launch.py` が自前のミキサー + rsp も起動する（`/joint_states` に発行元 1 つ）ので、この確認では `/joint_states` と `/actual/joint_states` が両方あるのは正常。Task 12 で整理する。

- [ ] **Step 5: README に使い方（bringup から使うのが普通、単体なら上のコマンド）、トピックと TF の表、パラメータ表（`attitude_source` / `height_mode` の意味、見え方の調整の仕方）を書く**

- [ ] **Step 6: Commit**（rabbits_gui）

```bash
git add launch/gamma_rviz.launch.py rviz/gamma.rviz CMakeLists.txt README.md
# ユーザーの承認後
git commit -m "Command と Actual の 2 体を表示する launch と rviz 設定を追加する"
```

- [ ] **Step 7: push**（ユーザーの承認後）: `git push -u origin main`。CI が通ることを確認: `gh run watch` または `gh run list -R rabbits-robotics/rabbits_gui`。

---

### Task 12: bringup と rabbits_ws を差し替える

**Files:**
- Modify: `rabbits_ws/src/rabbits_bringup/launch/gamma.launch.py`、`launch/gamma_sim.launch.py`
- Delete: `rabbits_ws/src/rabbits_bringup/rviz/gamma.rviz`
- Modify: `rabbits_ws/src/rabbits_bringup/package.xml`（`<exec_depend>rabbits_gui</exec_depend>`）、`gamma.repos`（rabbits_gui を追加）、`README.md`（rviz の説明を gui に）
- Modify: `rabbits_ws/default_package_list.repos`、`rabbits_ws/ci.repos`（rabbits_gui を追加）

**Interfaces:**
- Consumes: Task 11 の `rabbits_gui/launch/gamma_rviz.launch.py`（引数 `rviz`）

- [ ] **Step 1: `gamma.launch.py`**: `linkage_node`、`robot_state_publisher`、`rviz_node` を消し、`IncludeLaunchDescription(PythonLaunchDescriptionSource(<rabbits_gui>/launch/gamma_rviz.launch.py), condition=with_rviz)` に置き換える。`bridge_node_for_rviz`（`joint_states → motor_joint_states` のリマップ）はそのまま。CMake の `rviz` ディレクトリの install を消す。

- [ ] **Step 2: `gamma_sim.launch.py`**: 同様に `linkage_node`、`robot_state_publisher`、`rviz_node` を include に置き換え、`launch_arguments={'rviz': LaunchConfiguration('rviz')}`。bridge の `joint_states → motor_joint_states` リマップはそのまま。

- [ ] **Step 3: `rviz/gamma.rviz` を `git rm`。package.xml、gamma.repos、rabbits_ws の 2 つの repos を更新。README の「rviz」の記述を「rabbits_gui の gamma_rviz.launch.py（Command / Actual の 2 体）」に。**

- [ ] **Step 4: ビルドと通し確認**

Run: `WS_TEST rabbits_bringup`（lint のみ）
Run（コンテナ内）: `ros2 launch rabbits_bringup gamma_sim.launch.py input:=none rviz:=false` → 別端末で `ros2 topic list | grep joint_states`
Expected: `/motor_joint_states`、`/motor_commands`、`/command/joint_states`、`/actual/joint_states` があり、**`/joint_states` が無い**。`ros2 run tf2_ros tf2_echo base_footprint actual/base_link` が出る。

- [ ] **Step 5: 画面がある環境なら `rviz:=true` で 2 体が重なって表示され、`ros2 topic pub /reference_command …`（Task 11 Step 4）で両方の脚が動き、Actual がランプで追いつくのを確認する**（WSLg。できなければ TODO に残して先へ）

- [ ] **Step 6: Commit**（rabbits_bringup、rabbits_ws）

```bash
# rabbits_bringup
git add launch/gamma.launch.py launch/gamma_sim.launch.py package.xml gamma.repos README.md CMakeLists.txt && git rm rviz/gamma.rviz
# ユーザーの承認後
git commit -m "rviz の表示を rabbits_gui の launch に差し替える"
# rabbits_ws
git add default_package_list.repos ci.repos
git commit -m "rabbits_gui を repos に追加する"
```

---

### Task 13: gamma_turret_fw が `MOTOR_COMMAND` を送る（実機確認後にコミット）

**Files:**
- Modify: `fw_ws/gamma_turret_fw/components/rabcl`（サブモジュールを Task 1 のコミットへ）
- Modify: `fw_ws/gamma_turret_fw/src/comm.hpp`、`src/comm.cpp`
- Modify: `fw_ws/gamma_turret_fw/src/control.hpp`、`src/control.cpp`
- Modify: `fw_ws/gamma_turret_fw/src/main.cpp`（`LogPc`）
- Modify: `fw_ws/gamma_turret_fw/README.md`（`comm.hpp` の行、手順）

**Interfaces:**
- Consumes: Task 1 の `MotorCommand` / `EncodeMotorCommand` / `MAX_MOTOR_COMMANDS`
- Produces:
  ```cpp
  // Comm（タスク文脈から）: 次の送信スロットで 1 フレームにして送る。count 0 は「送らない」
  void Comm::SetMotorCommands(const rabcl::protocol::MotorCommand * cmds, uint8_t count);
  uint32_t Comm::motor_command_frames() const;  // 送った MOTOR_COMMAND フレーム数（ログ用）
  // Controller: Tick の最後に、前回 Tick 以降に commanded が立った関節を集めて comm_.SetMotorCommands
  ```
  `Controller::JointState` に `bool commanded = false; float effort = 0.0f;` を足す。`BuildWheel`（`target = v`、`effort 0`）、`BuildLeg` の MIT 送信時（`target = mit.pos`、`effort = mit.tff`。トリップ時のディセーブル送信では立てない）、`BuildYaw`（`target`、`effort = torque`）で `commanded = true`。`Tick` が `Critical` の下で集めて `commanded = false` に戻す。位置制御（脚・Yaw）は `position = target, velocity = 0`、車輪は `velocity = target, position = 0`。

- [ ] **Step 1: サブモジュール更新**: `cd fw_ws/gamma_turret_fw/components/rabcl && git fetch && git checkout <Task 1 のコミット>`（または `main`）

- [ ] **Step 2: Comm**: `motor_cmds_[robot::JOINT_COUNT]`、`motor_cmd_count_`、`SetMotorCommands`（`Lock` 下でコピー）、`TxTask` の `SendJointStates()` の直後に `SendMotorCommands()`（`Lock` 下で取り出して `count_ = 0`、`count > 0` なら `EncodeMotorCommand` → `Send`、`motor_command_frames_++`）。ヘッダ冒頭コメントの上り一覧に `MOTOR_COMMAND` を足す。

- [ ] **Step 3: Controller**: Interfaces のとおり。`Tick` の末尾（`comm_.SetErrorFlags(flags)` の前後）に収集と `comm_.SetMotorCommands(cmds, n)` を足す。`control.hpp` の「Comm はタスク文脈から」のコメントは守られている（Tick はタスク）。

- [ ] **Step 4: `LogPc` に ` | motor_cmd frames=%lu` を足す（`comm.motor_command_frames()`）**

- [ ] **Step 5: ビルド**

Run（PowerShell、cwd `fw_ws/gamma_turret_fw`）: `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run`
Expected: SUCCESS、警告なし

- [ ] **Step 6: README**: `src/comm.hpp` の行に `MOTOR_COMMAND`（Tick が集めた「そのティックにモータへ送った指令」を 100 Hz）を足し、手順に「`ros2 topic hz /motor_commands` が 100 Hz、`echo` で脚の position が指令どおり」を足す。

- [ ] **Step 7: 書き込みと実機確認（ユーザーと一緒に。24 V を入れて脚を動かす）**

- 書き込み: `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -t upload`（24 V は切った状態で。書き込み後に入れる）
- PC 側: TODO.md の環境立ち上げ手順（usbipd attach、WSL Ubuntu、コンテナ）→ `ros2 launch rabbits_bringup gamma.launch.py device:=/dev/serial/by-id/usb-FTDI_FT230X_Basic_UART_DP04TJ8I-if00-port0 input:=gamepad gamepad:=onefun_ps4 rviz:=true`
- 確認: `ros2 topic hz /motor_commands` ≈ 100 Hz、`ros2 topic echo /motor_commands --once` に脚 4 本（24 V 入り・イネーブル後）と車輪 4 つ。rviz で Command（不透明）と Actual（半透明）が重なり、ゲームパッドで車高を変えると Command が先に動き Actual が追いつく。IMU で機体を傾けると Actual の胴体だけ傾く。`height_mode:=plane` との見え方を比べる（`ros2 param set /imu_footprint_node height_mode plane`）。
- 結果を README の手順と `docs/2026-10-25-control-bringup-checklist.md` に追記。

- [ ] **Step 8: Commit**（gamma_turret_fw。実機確認が取れてから）

```bash
git add components/rabcl src/comm.hpp src/comm.cpp src/control.hpp src/control.cpp src/main.cpp README.md docs/2026-10-25-control-bringup-checklist.md
# ユーザーの承認後
git commit -m "モータへの指令を MOTOR_COMMAND で PC に返す"
```

---

## 自己レビュー（計画作成時）

- 設計書 4〜12 章 → Task 1〜13 にそれぞれ対応。13 章の判断（トリップ除外、Tick 収集、fill_zero_joints、leg_azimuth の移動、既定 lowest_wheel）はすべて該当タスクの Interfaces か Step に入っている。
- 型の一致: `MotorCommand{id, position, velocity, effort}` を Task 1 で定義し、2・3・8・13 が同じ並びで使う。`FootprintParams{leg_radius, wheel_radius, leg_azimuth[4]}` を Task 4 で定義し、5・10 が使う。`ImuFootprintNode::Compute(JointState, tf2::Quaternion, double)` を Task 10 で定義し、11 の launch はそのノードを起動するだけ。
- Review Focus の 5 項目は Task 3、10、10、6、8 のテストに入っている。
- Task 7 と 8 は同じリポジトリの連続コミットで、7 を先にしないと 8 のビルドが `leg.azimuth` を必須のまま残す。順序どおりに進める。
- Task 12 の Step 5（rviz を実際に見る）は画面の有無で飛ばすことがある。その場合 Task 13 の実機確認で一緒に見る。
