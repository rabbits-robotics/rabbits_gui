# rosbag の再生ビューア 3 段目（温度のグラフ）実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** モータの温度とエラーコードが bag に入るようにし、bag の再生の画面に、モータごとの温度のグラフを出す。

**Architecture:** 温度とエラーコードは、ファームウェアが `JOINT_STATE` の中ですでに送っていて、bridge が ROS のメッセージに写すときに捨てている。新しいメッセージ `rabbits_msgs/MotorStatus` を作り、bridge が `joint_states` と同じ時刻で `motor_status` に出す。再生側は、`motor_plot_node` が `motor_status` を購読して、関節ごとの温度を `plot/<短い名前>/temperature` に出す（2 段目で rviz 設定に置いたグラフが、これで表示される）。ファームウェアは変えない。

**Tech Stack:** ROS 2 Jazzy、C++17、ament_cmake、rosidl、gtest、jsk_rviz_plugins 3.0.2（Plotter2D。実行時のみ）

**Spec:** `rabbits_ws/src/rabbits_gui/docs/superpowers/specs/2026-12-05-bag-replay-viewer-design.md`（この計画は 10 節の 3 段目。8.1〜8.3 節、9.1 節、9.5 節）

## Global Constraints

2 段目の計画（同じフォルダの `2026-12-05-bag-replay-viewer-stage2.md`）の Global Constraints を、そのまま守る（コミットと push の承認、個人情報の検査、C++ の書き方、名前空間の別名の禁止、`types/` `core/` `node/` `panel/` の分け方、jsk にビルド時に依存させない、README のテンプレート、`WS_TEST <pkg>` と `SHOT <名前>` の意味、手元の bag、関節名と短い名前）。この段で足す決まり:

- 触るリポジトリは 6 つ。rabbits_msgs → rabcl_ros2 → rabbits_bridge → rabbits_gui → rabbits_bringup → gamma（`robot_ws/gamma`）。各リポジトリの CI は依存先の `main` を取ってくるので、**push はこの順**にする。前のリポジトリの CI が通ってから次を push する。
- ファームウェア（`fw_ws/`）と rabcl は変えない。UART の通信量も変わらない。
- `motor_status` の周期は `joint_states` と同じ 100 Hz のまま（間引かない。ユーザー決定）。
- 共通ライブラリ（rabcl_ros2）とブリッジ（rabbits_bridge）に、機体固有の値（関節名、上限）を入れない。関節名の並びは、今までどおり bridge のパラメータ `joints` から引く。
- ファームウェア、ライブラリ、ROS 2 パッケージの README に、使用機体や機体管理リポジトリへのリンクを書かない。
- Pi に上げるのは rabbits_msgs、rabcl_ros2、rabbits_bridge の 3 つだけ（rabbits_bringup の `gamma.repos` の版を進める）。rabbits_gui の版は進めない（Pi でパネルのビルドに Qt と rviz の開発用パッケージが要るようになるため）。rabcl の版も進めない（gamma_turret_fw の submodule と同じコミットに保つ）。
- Pi への反映と実機での確認（Task 7）は、ユーザーと一緒に行う。ユーザーが配線や組立をしている間に、頼まれていない変更を進めない。
- 温度のグラフの範囲: 枠の下端が 20 ℃、上端が 80 ℃（`LEG_TEMP_LIMIT`）。Plotter2D は設定した範囲の上下に (max − min) / 2 の余白を足して描くので、`min value` 35、`max value` 65 にする。色は 35 ℃ から変わり始め、65 ℃ で真っ赤。
- 右後の車輪（`wheel_br`）は、温度の表示が 194 ℃ で固定になっている個体。特別扱いしない（グラフは常に赤で、線は枠の上で切れる）。機体の個体の話なので、パッケージの README には書かず、機体管理リポジトリ gamma の README「運用上の注意」に 1 行書く（Task 6）。

## Review Focus

- **古い bag（`motor_status` が無い）を再生したとき。** 温度のグラフは出ず（枠も出ない）、ほかは今までどおり動くこと。エラーや警告が出続けないこと。→ Task 5 の Step 8 で画面を確かめる。
- **`MotorStatus` の `name` と `temperature` の長さが違う。** 短いほうまでを使い、落ちないこと。→ Task 5 のテスト `TemperatureShorterThanNamesIsCut`。
- **復電の直後に、関節の数が増減する。** メッセージに無い関節の温度は出さない。並びが変わっても名前で引く。→ Task 5 のテスト `TemperatureIsLookedUpByName`、`TemperatureOfMissingJointIsSkipped`。
- **温度が NaN、または 194 ℃ のような範囲外。** NaN は出さない。範囲外の値はそのまま出す（グラフが枠の上で切れる）。→ Task 5 のテスト `NanTemperatureIsSkipped`、`TemperatureIsNotClamped`。
- **`JOINT_STATE` の関節番号が全部、bridge の知らない番号。** `joint_states` と同じく、`motor_status` も出さない。一部だけ知らないときは、知っている分だけを両方に同じ並びで出す。→ Task 4 のテスト `UnknownJointIdIsSkippedInMotorStatus`、`AllUnknownJointIdsPublishNoMotorStatus`。

---

### Task 1: 2 段目のレビューの軽い指摘を直す（rabbits_gui）

**Files:**
- Modify: `src/core/status_text.cpp`、`test/test_status_text.cpp`、`test/test_status_text_node.cpp`
- Modify: `src/node/status_text_node.cpp`、`include/rabbits_gui/node/status_text_node.hpp`
- Modify: `src/panel/input_panel.cpp`、`include/rabbits_gui/panel/input_panel.hpp`
- Modify: `launch/gamma_replay_view.launch.py`
- Modify: `README.md`

**Interfaces:**
- Produces: `status_text` の 2 行目は `HP <hp> / <max> | 熱量 <heat> / <max>`（区切りが空白 3 つから ` | ` に変わる）

- [ ] **Step 1: 失敗するテストを書く**
  - `test/test_status_text.cpp`: 2 行目を期待している全テストの期待値を、区切り ` | ` に書き換える（例: `"モード: 通常\nHP 180 / 200 | 熱量 40 / 90"`。無効のときは `"HP -- / -- | 熱量 -- / --"`）。
  - `test/test_status_text_node.cpp` に足す:
    - `SpinValueOutOfRangeThrows`: `spin_value` = 257 で `std::invalid_argument`
    - `NegativeSlowValueThrows`: `slow_value` = −1 で `std::invalid_argument`
    - `NonPositiveTimeoutThrows`: `timeout` = 0.0 で `std::invalid_argument`
    - `GoesBackToDashesWhenTimeGoesBack`: `use_sim_time` = true。`/clock` に 100.0 秒を出し、`game_data_robot`（HP 180 / 200）を出して、テキストに `HP 180 / 200` が出るのを待つ。次に `/clock` に 50.0 秒を出し、テキストが `HP -- / --` に戻るのを待つ（3 秒以内）。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
  Expected: 区切りのテストと、例外の 3 つが失敗する。`GoesBackToDashesWhenTimeGoesBack` は、中のロジックがすでに扱っているので通るはず（通らなければ、ノードの層の欠陥として Step 3 で直す）。
- [ ] **Step 3: 実装する**
  - `src/core/status_text.cpp`: HP と熱量の間の区切りを ` | ` にする。
  - `src/node/status_text_node.cpp`: `spin_value` と `slow_value` が 0〜255 の外、`timeout` が 0 以下（NaN を含む）のとき `std::invalid_argument`。ヘッダのコメントに書く。
  - `src/panel/input_panel.cpp`: `paintEvent` で、`history_.Stale(now)` のときは、キーとボタンを「どれも押していない」として描く（空の `GameDataInput` を使う）。薄くするのは今までどおり。
  - include の並び: `include/rabbits_gui/node/status_text_node.hpp`、`include/rabbits_gui/panel/input_panel.hpp`、`test/test_status_text_node.cpp` で、`<rabbits_msgs/...>` を ROS のグループから出し、そのあとに「他リポジトリ」のグループとして空行で分けて置く。
  - `launch/gamma_replay_view.launch.py`: `motor_plot_node` と `status_text_node` に `namespace='/'` を付ける（名前空間つきで include されても、rviz 設定の絶対名 `/plot/...`、`/status_text` と合うようにする）。コメントに理由を書く。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`。`test_status_text_node` は単体で 3 回続けて通ること）
- [ ] **Step 5: 画面と launch を確かめる**
  - 画面（12-03 の bag、Space の場面）: テキストの 2 行目が `HP 200 / 200 | 熱量 0 / 90` と読める。`SHOT t1-text`。
  - 入力パネル: プレーヤーを `--topics /joint_states` だけで起動し（`--clock 100` は付ける）、`ros2 topic pub --once /game_data_input rabbits_msgs/msg/GameDataInput "{key_space: true}"` を出す。Space が青くなり、bag の時刻で 0.5 秒たつと、パネルが薄くなって Space の青が消える。`SHOT t1-stale`。
  - launch: `PushRosNamespace('x')` で `gamma_replay_view.launch.py` を include する使い捨ての launch（スクラッチに置く。リポジトリに入れない）を起動し、`ros2 topic list` に `/plot/yaw/effort` と `/status_text` があり、`/x/plot/...` が無いこと。
- [ ] **Step 6: README を直す**: 「使い方」と `status_text_node` の表で、テキストの例や説明に空白 3 つの区切りが出てくる所があれば ` | ` に合わせる。
- [ ] **Step 7: Commit**（メッセージ: `レビューの指摘を直す（テキストの区切り、パラメータの検査、入力パネルの古いキー、launch の名前空間）`）

### Task 2: `MotorStatus.msg`（rabbits_msgs）

**Files:**
- Create: `rabbits_msgs/msg/MotorStatus.msg`
- Modify: `rabbits_msgs/CMakeLists.txt`（`msg_files` に足す）、`rabbits_msgs/README.md`（メッセージの表に 1 行）

**Interfaces:**
- Produces: `rabbits_msgs/msg/MotorStatus`

```
# モータの状態のうち、sensor_msgs/JointState に入らないもの。配列は同じ長さで、同じ添字が同じ関節
std_msgs/Header header
string[] name           # URDF の関節名
float32[] temperature   # [℃]
uint8[] error           # 0 = 正常。意味はモータの種類ごと
```

- [ ] **Step 1: ファイルを足す。** README の表の行は「`MotorStatus` | モータの状態のうち `sensor_msgs/JointState` に入らないもの（温度、エラーコード）」。
- [ ] **Step 2: 確かめる**
  Run: `WS_TEST rabbits_msgs`、続けて `docker exec ws_dev bash -lc "cd ~/rabbits_ws && source install/setup.bash && ros2 interface show rabbits_msgs/msg/MotorStatus"`
  Expected: テスト失敗 0。`interface show` に上の 4 フィールドが出る。
- [ ] **Step 3: Commit**（`MotorStatus メッセージを追加する`）→ 承認を得て push → CI 成功を確かめる

### Task 3: `Convert::MotorStatusToMsg`（rabcl_ros2）

**Files:**
- Modify: `rabcl_ros2/include/rabcl_ros2/convert.hpp`、`rabcl_ros2/src/convert.cpp`
- Test: `rabcl_ros2/test/test_convert.cpp`
- Modify: `rabcl_ros2/README.md`（構成の表の `Convert` の説明に `rabbits_msgs/MotorStatus` を足す）

**Interfaces:**
- Consumes: `rabbits_msgs::msg::MotorStatus`（Task 2）、`rabcl::protocol::JointState`（`id`、`temperature`、`error`）
- Produces:
  ```cpp
  // JOINT_STATE → MotorStatus（温度とエラーコード）。名前の引き方と戻り値は JointStatesToMsg と同じ。
  // header には触らない（呼ぶ側が joint_states と同じ時刻を入れる）
  static bool MotorStatusToMsg(
    const rabcl::protocol::JointState * joints, uint8_t count,
    const std::vector<std::string> & names, rabbits_msgs::msg::MotorStatus & msg);
  ```

- [ ] **Step 1: 失敗するテストを書く**（`test/test_convert.cpp`）

```cpp
TEST(Convert, MotorStatusToMsgUsesNamesByIndex)
{
  const JointState joints[2] = {
    {2, 1.0f, 2.0f, 3.0f, 40.0f, 0},
    {0, -1.0f, -2.0f, -3.0f, 30.5f, 3},
  };
  const std::vector<std::string> names = {"a", "b", "c"};
  rabbits_msgs::msg::MotorStatus msg;
  EXPECT_TRUE(Convert::MotorStatusToMsg(joints, 2, names, msg));
  ASSERT_EQ(msg.name.size(), 2u);
  ASSERT_EQ(msg.temperature.size(), 2u);
  ASSERT_EQ(msg.error.size(), 2u);
  EXPECT_EQ(msg.name[0], "c");
  EXPECT_EQ(msg.name[1], "a");
  EXPECT_FLOAT_EQ(msg.temperature[0], 40.0f);
  EXPECT_FLOAT_EQ(msg.temperature[1], 30.5f);
  EXPECT_EQ(msg.error[0], 0);
  EXPECT_EQ(msg.error[1], 3);
}

TEST(Convert, MotorStatusToMsgSkipsUnknownId)
{
  const JointState joints[2] = {{5, 0, 0, 0, 50.0f, 1}, {1, 0, 0, 0, 35.0f, 0}};
  const std::vector<std::string> names = {"a", "b", "c"};
  rabbits_msgs::msg::MotorStatus msg;
  EXPECT_FALSE(Convert::MotorStatusToMsg(joints, 2, names, msg));
  ASSERT_EQ(msg.name.size(), 1u);
  EXPECT_EQ(msg.name[0], "b");
  EXPECT_FLOAT_EQ(msg.temperature[0], 35.0f);
  EXPECT_EQ(msg.error[0], 0);
}

TEST(Convert, MotorStatusToMsgClearsOldContent)
{
  rabbits_msgs::msg::MotorStatus msg;
  msg.name = {"old"};
  msg.temperature = {99.0f};
  msg.error = {9};
  EXPECT_TRUE(Convert::MotorStatusToMsg(nullptr, 0, {"a"}, msg));
  EXPECT_TRUE(msg.name.empty());
  EXPECT_TRUE(msg.temperature.empty());
  EXPECT_TRUE(msg.error.empty());
}
```

- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabcl_ros2`。関数が無くてコンパイル失敗）
- [ ] **Step 3: 実装する。** `JointStatesToMsg` と同じ形。ヘッダに `<rabbits_msgs/msg/motor_status.hpp>` を足す。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabcl_ros2`）
- [ ] **Step 5: Commit**（`JOINT_STATE を MotorStatus に変換する関数を追加する`）→ 承認を得て push → CI 成功を確かめる

### Task 4: bridge が `motor_status` を出す（rabbits_bridge）

**Files:**
- Modify: `rabbits_bridge/include/rabbits_bridge/robot_bridge_node.hpp`、`rabbits_bridge/src/robot_bridge_node.cpp`
- Test: `rabbits_bridge/test/test_robot_bridge.cpp`
- Modify: `rabbits_bridge/README.md`（出力トピックの表に 1 行）

**Interfaces:**
- Consumes: `rabcl_ros2::Convert::MotorStatusToMsg`（Task 3）
- Produces: トピック `motor_status`（`rabbits_msgs/MotorStatus`、キュー 10）。`JOINT_STATE` を 1 つ受けるたびに、`joint_states` と一緒に 1 つ出す。`header.stamp` は同じフレームの `joint_states` と同じ値。関節の並びも同じ。`joint_states` を出さないとき（知っている関節が 1 つも無い）は、`motor_status` も出さない。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_robot_bridge.cpp`。既存の `WriteJointState` と `SpinFor` を使う）
  - `JointStateFramePublishesMotorStatus`: `WriteJointState({{0, 1.0f, 2.0f, 3.0f, 40.0f, 0}, {2, -1.0f, -2.0f, -3.0f, 30.5f, 3}})`。`motor_status` を 1 つ受け、`name` が `{"j0", "j2"}`、`temperature` が `{40.0f, 30.5f}`、`error` が `{0, 3}`。同じテストで `joint_states` も購読し、2 つの `header.stamp` が等しい。
  - `UnknownJointIdIsSkippedInMotorStatus`: `WriteJointState({{5, 0, 0, 0, 50.0f, 1}, {1, 0, 0, 0, 35.0f, 0}})`。`motor_status` の `name` が `{"j1"}`、`temperature` が `{35.0f}`。
  - `AllUnknownJointIdsPublishNoMotorStatus`: `WriteJointState({{5, 0, 0, 0, 50.0f, 0}})`。`motor_status` も `joint_states` も 0 個。
  - 既存の `SystemFrameDoesNotPublishJointOrImu` に、`motor_status` が 0 個であることを足す。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_bridge`）
- [ ] **Step 3: 実装する。** `JOINT_STATE` の分岐で、`joint_states` を出した直後に `MotorStatusToMsg` の結果を、同じ `header.stamp` で出す。未知の番号の警告は今までの 1 回だけ（2 重に出さない）。ヘッダ冒頭の出力の一覧に `motor_status` を足す。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_bridge`）
- [ ] **Step 5: 偽ファームで通しで確かめる**
  Run（`ws_dev` の中）: `ros2 launch rabbits_bringup gamma_sim.launch.py` を裏で起動し、8 秒待ってから `ros2 topic hz /motor_status`（6 秒）と `ros2 topic echo --once /motor_status`
  Expected: 約 100 Hz。`name` が `joint_states` と同じ 10 個で同じ並び、`temperature` と `error` が同じ長さ。
- [ ] **Step 6: README の表に足す**: 「出力 | `motor_status` | `rabbits_msgs/MotorStatus` | モータの温度とエラーコード。`joint_states` と同じ時刻、同じ関節の並び」
- [ ] **Step 7: Commit**（`モータの温度とエラーコードを motor_status に出す`）→ 承認を得て push → CI 成功を確かめる

### Task 5: 温度のグラフ（rabbits_gui）

**Files:**
- Modify: `include/rabbits_gui/core/motor_plot.hpp`、`src/core/motor_plot.cpp`
- Modify: `include/rabbits_gui/node/motor_plot_node.hpp`、`src/node/motor_plot_node.cpp`
- Modify: `CMakeLists.txt`（`motor_plot_node` と `motor_plot_node_lib` の依存に `rabbits_msgs`）
- Test: `test/test_motor_plot.cpp`、`test/test_motor_plot_node.cpp`
- Modify: `rviz/gamma_replay.rviz`、`README.md`、`images/gamma_replay.png`、`docs/superpowers/specs/2026-12-05-bag-replay-viewer-design.md`（9.1、9.5）

**Interfaces:**
- Consumes: `rabbits_msgs::msg::MotorStatus`（Task 2）
- Produces:
  ```cpp
  // joints に載っている関節のうち、names にあって temperatures に値があるものだけ、温度を返す（joints の順）。
  // 関節は名前で引く。値はそのまま（絶対値にしない、範囲に収めない）。NaN は返さない
  std::vector<PlotValue> TemperaturePlotValues(
    const std::vector<PlotJoint> & joints, const std::vector<std::string> & names,
    const std::vector<float> & temperatures);
  ```
  `motor_plot_node`: 入力 `motor_status`（`rabbits_msgs/MotorStatus`、キュー 10）、出力 `plot/<短い名前>/temperature`（`std_msgs/Float32`）。入力を受けるたびに出す。山の保持（`peak_hold`）は温度には使わない。

- [ ] **Step 1: 失敗するテストを書く**
  - `test/test_motor_plot.cpp`（既存の `Joints()` を使う）:
    - `TemperatureIsLookedUpByName`: names `{"left_back_leg_joint", "yaw_joint"}`、temperatures `{52.5f, 41.0f}` → `{{"yaw", 41.0f}, {"leg_bl", 52.5f}}`（joints の順）
    - `TemperatureOfMissingJointIsSkipped`: names `{"yaw_joint"}`、temperatures `{41.0f}` → 1 個だけ
    - `TemperatureIsNotClamped`: `{"right_back_wheel_joint"}`、`{194.0f}` → `{"wheel_br", 194.0f}`。`{"yaw_joint"}`、`{-5.0f}` → `{"yaw", -5.0f}`（絶対値にしない）
    - `NanTemperatureIsSkipped`: `{"yaw_joint", "pitch_joint"}`、`{NaN, 33.0f}` → `{{"pitch", 33.0f}}`
    - `TemperatureShorterThanNamesIsCut`: names 2 個、temperatures 1 個 → 1 個目だけ
  - `test/test_motor_plot_node.cpp`:
    - `PublishesTemperaturePerJoint`: パラメータ `{"yaw_joint", "left_back_leg_joint"}` / `{"yaw", "leg_bl"}`。`motor_status` に name `{"left_back_leg_joint", "pitch_joint", "yaw_joint"}`、temperature `{52.5f, 33.0f, 41.0f}`、error `{0, 0, 0}` を出す。`plot/yaw/temperature` に 41.0、`plot/leg_bl/temperature` に 52.5 が 1 つずつ届く。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`。関数が無くてコンパイル失敗）
- [ ] **Step 3: 実装する。** `TemperaturePlotValues` は `EffortPlotValues` と同じ引き方。ノードは、コンストラクタで関節ごとに温度の publisher を作り、`motor_status` のコールバックで出す。ヘッダ冒頭の入出力のコメントを直す。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`。`test_motor_plot_node` は単体で 3 回続けて通ること）
- [ ] **Step 5: rviz 設定を直す**（`rviz/gamma_replay.rviz`。行単位の書き換えにして、ほかの行に触らない）
  - グラフは 1 関節につき「トルク / 電流（200 × 110）」と「温度（108 × 110）」を横に並べ、それを 2 列 × 5 行に置く。左の列が Yaw と車輪 FR / FL / BR / BL、右の列が Pitch と脚 FR / FL / BR / BL。列 `col`（0 / 1）、行 `row`（0〜4）で:
    - トルク / 電流: `left` = 8 + 320 × col、`top` = 6 + 136 × row、`width` 200、`height` 110
    - 温度: `left` = 212 + 320 × col、`top` = 6 + 136 × row、`width` 108、`height` 110、`min value` 35、`max value` 65、`text size` 10、`text size in plot` 12、`linewidth` 2
  - テキスト（`jsk_rviz_plugin/String`）: `left` 648（幅 500 のまま）
  - 視点: `Focal Point` を X 0.31、Y −0.30、Z 0.05 にする（グラフが左を広く使うので、モデルを右に寄せる）
  - 色: 全 20 枚の `foreground color` を `60; 255; 60`（緑）にする。上限の色（赤）は今のまま。今の水色は、赤との中間が灰色になって、黒地で読みにくい。緑なら中間が黄土色〜橙になる。
- [ ] **Step 6: README と設計書を直す**
  - README「インターフェース」: `motor_plot_node` の表に、入力 `motor_status` と出力 `plot/<短い名前>/temperature` を足す。`gamma_replay_view.launch.py` の表に、入力 `/motor_status` と出力 `/plot/<短い名前>/temperature` を足す。
  - README「使い方」の画面の見方: グラフの行を、トルク / 電流と温度が隣り合うこと、温度の枠は 20〜80 ℃ で 65 ℃ 以上が真っ赤、に直す。
  - README「運用上の注意」: 「温度のグラフは置いてあるが出ない」の行を、「`motor_status` が入っていない古い bag では、温度のグラフは出ない（枠も出ない）」に替える。「右後の車輪は温度の表示が 194 ℃ で固定の個体」は機体固有なので書かず、「温度が範囲を超えると、線は枠の上で切れ、数値で読む」と書く。
  - 設計書 9.1（`motor_status` の購読、温度はそのまま出す）と 9.5（配置、温度の範囲、色、視点）を、今の結論に合わせる。
- [ ] **Step 7: 仮の温度で画面を確かめる**（確認用のコンテナ、12-03 の bag）
  Run: 1 行の launch で起動し、別に `ros2 topic pub -r 100 /motor_status rabbits_msgs/msg/MotorStatus` で、10 関節の名前と温度 `[41, 33, 38, 36, 194, 37, 52, 49, 66, 58]`、error 全部 0 を流す。Space + 左リーンの場面で `SHOT t5-temperature`。
  Expected: 温度のグラフ 10 枚が、それぞれのトルク / 電流の右隣に出る。41 / 33 は緑、52 / 49 は中間の色、66 と 194 は赤。194 は線が枠の上で切れる。テキストとモデルがグラフに隠れない。描画が 20 fps 以上。
- [ ] **Step 8: 古い bag で確かめる**（`motor_status` を流さずに、同じ場面）
  Expected: 温度のグラフは 1 枚も出ない（トルク / 電流の右隣が空く）。ほかは今までどおり。launch のログに、エラーや繰り返す警告が無い。`SHOT t5-old-bag`。この絵を `images/gamma_replay.png` にする（温度の入った bag が撮れたら Task 7 で差し替える）。
- [ ] **Step 9: Commit**（`温度のグラフを出す`）→ 承認を得て push → CI 成功を確かめる

### Task 6: Pi が使う版と、記録するトピック（rabbits_bringup、gamma）

**Files:**
- Modify: `rabbits_ws/src/rabbits_bringup/gamma.repos`（`rabbits_msgs`、`rabcl_ros2`、`rabbits_bridge` の `version`）
- Modify: `rabbits_ws/src/rabbits_bringup/launch/gamma_replay.launch.py`（冒頭の説明だけ）
- Modify: `robot_ws/gamma/pi/gamma_record.sh`、`robot_ws/gamma/README.md`（「運用上の注意」に 1 行）

**Interfaces:**
- Consumes: Task 2〜4 で push したコミット（3 つのリポジトリの `origin/main` の先頭）

- [ ] **Step 1: `gamma.repos` の 3 つの `version` を、push 済みのコミットに進める。** `rabcl`、`rabbits_interface`、`rabbits_description`、`rabbits_sim`、`rabbits_gui` は変えない。
  Run: 各リポジトリで `git rev-parse origin/main` を取り、`gamma.repos` と見比べる。
- [ ] **Step 2: 固定した版でビルドが通ることを確かめる**
  Run: 確認用のコンテナの中の空のフォルダで `vcs import src < gamma.repos` → `colcon build --packages-up-to rabbits_bridge`
  Expected: 失敗 0。
- [ ] **Step 3: `gamma_replay.launch.py` の冒頭の説明**の「Command / Actual の 2 体 + 再生パネルつきの rviz2」を、「Command / Actual の 2 体、グラフ、テキスト、入力パネル、再生パネルつきの rviz2」に直す。
- [ ] **Step 4: `gamma_record.sh`**: `TOPICS` に `/motor_status` を足す。冒頭の目安のコメントを「100 Hz × 5 トピック + 50 Hz × 2 で、およそ 850 MB/h（実測で直す）→ 20 GB で約 24 時間」にする。
  Run: `bash -n robot_ws/gamma/pi/gamma_record.sh`
  Expected: 構文エラーなし。
- [ ] **Step 5: gamma の README「運用上の注意」に 1 行足す**: 「右後の車輪のモータは、温度の表示が 194 ℃ で固定になっている個体。bag の再生では、このモータの温度のグラフが常に赤になる」。
- [ ] **Step 6: テスト**（`WS_TEST rabbits_bringup`）
- [ ] **Step 7: Commit**（rabbits_bringup: `gamma が使う版を進め、再生の launch の説明を直す`、gamma: `motor_status を記録する`）→ 承認を得て push

### Task 7: Pi への反映と、新しい bag での確認（ユーザーと一緒に）

**Files:**
- Modify: `rabbits_ws/src/rabbits_gui/images/gamma_replay.png`（温度の入った画面に差し替え）
- Modify: `robot_ws/gamma/pi/gamma_record.sh`（容量の目安を実測で直す。変わらなければ触らない）

- [ ] **Step 1: Pi に反映する**（ユーザーが Pi で行う。手順は gamma の README の「コミット固定版」）: rabbits_bringup を更新 → `vcs import src < src/rabbits_bringup/gamma.repos` → `colcon build` → `pi/` を入れ直す（`install.sh`）。
- [ ] **Step 2: 機体の電源を入れて確かめる**
  Run（Pi）: `ros2 topic hz /motor_status`、`ros2 topic echo --once /motor_status`
  Expected: 約 100 Hz。`name` が 10 個、温度が室温〜数十 ℃（右後の車輪だけ 194）、`error` が 0。
- [ ] **Step 3: 数分動かして記録し、bag を PC の `rabbits_ws/bag/` に持ってくる。**
  Run（PC）: `ros2 bag info <bag>`
  Expected: `/motor_status` が `/joint_states` とほぼ同じ数。1 時間あたりの容量を出し、`gamma_record.sh` の目安と 2 割以上違えばコメントを直す。
- [ ] **Step 4: 再生して確かめる**
  Run: `ros2 launch rabbits_bringup gamma_replay.launch.py bag:=<bag>`
  Expected: 温度のグラフ 10 枚に線と数値が出る。巻き戻しても、復電をまたいでも出続ける。動かした脚の温度が上がっていく。
- [ ] **Step 5: README のスクリーンショットを、この画面に差し替える。**
- [ ] **Step 6: Commit**（rabbits_gui: `docs: スクリーンショットを温度の入った画面にする`）→ 承認を得て push
