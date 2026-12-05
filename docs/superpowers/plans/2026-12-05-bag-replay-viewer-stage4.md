# rosbag の再生ビューア 4 段目（Ref の 3 体目）実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** bag の再生の画面に、3 体目のモデル Ref（上位の指令 `reference_command` を、偽ファームと同じ計算に通した「理想どおりならこう動く」姿）を出す。

**Architecture:** 焼き込み（`replay_bake`）が、bag を頭から通しながら偽ファームのモデル（rabbits_sim の `GammaModel`）を bag の時刻で 100 Hz に回し、その出力を `/reference/motor_commands` として再生用 bag に足す。再生時は、Cmd と同じ仕組み（ミキサー + robot_state_publisher）をもう 1 組、名前空間 `reference` で起動して写すだけにする。`GammaModel` は rabbits_sim から公開ライブラリとして使い、実ファームと同じく、IMU が届いていれば胴体の向きを IMU から取る口を足す。Ref は単色のモデルで描く。

**Tech Stack:** ROS 2 Jazzy、C++17、ament_cmake、gtest、rosbag2_cpp、xacro

**Spec:** `rabbits_ws/src/rabbits_gui/docs/superpowers/specs/2026-12-05-bag-replay-viewer-design.md`（この計画は 10 節の 4 段目。4 節の Ref の 2 つの選択、7 節の 2、8.5 節、8.6 節、9.5 節）

## Global Constraints

2 段目の計画（同じフォルダの `2026-12-05-bag-replay-viewer-stage2.md`）の Global Constraints を、そのまま守る（コミットと push の承認、個人情報の検査、C++ の書き方、名前空間の別名の禁止、`types/` `core/` `node/` `panel/` の分け方、README のテンプレート、`WS_TEST <pkg>` と `SHOT <名前>` の意味、関節名と短い名前）。この段で足す決まり:

- 触るリポジトリは 4 つ。rabbits_sim → rabbits_description → rabbits_gui → rabbits_bringup。各リポジトリの CI は依存先の `main` を取ってくるので、**push はこの順**にする。前のリポジトリの CI が通ってから次を push する。
- ファームウェア（`fw_ws/`）、rabcl、rabcl_ros2、rabbits_bridge は変えない。Pi には何も上げない（`gamma.repos` の版も進めない）。
- 偽ファームの計算は、実ファーム（gamma_turret_fw の `Controller`）と同じ式、同じ分岐にする。PC 側に「Reference → 関節角」の別の変換を書かない（設計書のアンチゴール）。使う部品は rabcl にあるものだけ。
- 偽ファームの定数は rabbits_sim の `config/gamma.yaml` だけに置く。同じ値を焼き込み専用のパラメータとして二重に持たない。
- `gamma_fake_node`（擬似端末で bridge と話す偽ファーム）は、IMU の口を呼ばない。定数を実ファームに合わせる分（Task 1）以外、振る舞いは変えない。
- `core/` は rclcpp にも ROS のメッセージにも触れない。bag のメッセージを復号する所（`rclcpp::Serialization`、rabcl_ros2 の `Convert`、tf2）は `node/` に置く。
- 再生時のノードは内部状態を持たない。Ref の計算（脚のランプ、胴体の向きの積分）は、焼き込みで済ませる。
- 既存の `rviz/gamma.rviz`、`launch/gamma_rviz.launch.py`、`imu_footprint_node` は変えない。
- 手元の bag（git 管理外、`rabbits_ws/bag/`）: `20261203-000057`（2 段目の計画にある時刻）、`20261201-001923`（`firmware_reboot` が 3 回）、`20261205-192222`（IMU のロールの符号を直したあと。機体が生きていた区間は始点から 0〜9 秒と 390〜472 秒、左リーン 417 秒、右リーン 428 秒、無限回転 450 秒前後）。
- 実ファームの値（gamma_turret_fw `src/robot.hpp`、`src/control.cpp`）: `SPIN_SPEED` 4.0 rad/s、`CHASSIS_ROT_SIGN` −1、`WHEEL_VEL_MAX` 24 rad/s、安定化モードの既定は 1（入）。

## Review Focus

- **古いファームで記録した bag。** 12-01 の bag は、`SPIN_SPEED` 2.0、旋回の符号を直す前のファームで記録した。Ref は今の定数で計算するので、その分が Ref と Cmd の差として見える（車輪の向きと速さ）。首の向きは IMU から取るので揃う。→ Task 8 の Step 5 で 12-01 の bag を見て、README「運用上の注意」に書く。
- **`reference_command` の配列の長さが食い違う、知らない関節名やモード名が入っている。** 食い違うメッセージは丸ごと捨て、知らない名前は読み飛ばす。落ちない。→ Task 6 のテスト `InconsistentReferenceIsDropped`、`UnknownNamesAreSkipped`。
- **IMU の四元数が全部 0、または NaN。** そのサンプルは無かったものとして扱う（0.5 秒続けば、旋回速度の積分に戻る）。→ Task 6 のテスト `InvalidQuaternionIsIgnored`。
- **bag に `reference_command` が 1 つも無い。** 焼き込みは成功し、`/reference/motor_commands` は 0 件。再生では Ref が出ないだけで、ほかは今までどおり。→ Task 6 のテスト `NoReferenceStillBakes`、Task 8 の Step 5。
- **偽ファームの定数を変えたのに、前に作った再生用 bag を使い続ける。** パラメータのハッシュを索引に書き、変わっていたら作り直す。前の版（Ref なし）の再生用 bag も、自動で作り直す。→ Task 6 のテスト `ParamsHashMismatchRebakes`、`OldVersionIndexRebakes`。
- **エポック秒を `float` に入れる。** `GammaModel` は時刻を `float` で持つ。エポック秒（1.8 × 10⁹）をそのまま渡すと、途絶の判定が 100 秒単位に丸まる。再生用 bag の始点からの秒を渡す。→ Task 5 のテスト `TimeIsRelativeToStart`。

---

### Task 1: 偽ファームの定数を実ファームに合わせる（rabbits_sim）

**Files:**
- Modify: `include/rabbits_sim/gamma_model.hpp`、`src/gamma_model.cpp`、`src/gamma_fake_node.cpp`、`config/gamma.yaml`
- Modify: `test/test_gamma_model.cpp`、`README.md`

**Interfaces:**
- Produces: `GammaConfig` に `float chassis_rot_sign;`（ミキサーに渡す旋回速度の符号。ファームの `CHASSIS_ROT_SIGN`）と `float wheel_vel_max;`（[rad/s] 車輪 1 つの指令の上限。ファームの `WHEEL_VEL_MAX`）。パラメータ名は `chassis.rot_sign`、`wheel.vel_max`。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_gamma_model.cpp`。フィクスチャの既定は `chassis_rot_sign` = 1.0、`wheel_vel_max` = 1000.0 にして、既存のテストの期待値を変えない。新しいテストは、その場で値を入れたモデルを作る）
  - `RotSignFlipsWheelRotation`: `wz` = 1.0 だけを指令。`chassis_rot_sign` = −1 のモデルの 4 輪の速度が、+1 のモデルの 4 輪の速度の符号違いになる。
  - `RotSignDoesNotFlipBodyIntegration`: 無限回転 + 首 Yaw の指令 0。1 秒後の首 Yaw の角度が、`chassis_rot_sign` = −1 と +1 で同じ（胴体の向きの積分には符号を掛けない。ファームと同じ）。
  - `TranslationShrinksWhenOverWheelLimit`: `wheel_vel_max` = 24、`spin_speed` = 4.0、無限回転 + `vx` = 1.0。4 輪とも絶対値が 24.0 以下（誤差 1e-3）で、4 輪の平均が旋回分 `chassis_rot_sign × 4.0 × body_d / wheel_d`（= 17.49）のまま。
  - `RotationAloneIsClampedToWheelLimit`: 無限回転 + `wz` = 3.0（合計 7.0 rad/s、旋回分 30.6）。4 輪とも ±24.0。
  - `UnderWheelLimitIsUnchanged`: `vx` = 0.6 だけ。`wheel_vel_max` = 24 と 1000 で、4 輪の速度が同じ。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_sim`）
  Expected: コンパイルエラー（`chassis_rot_sign`、`wheel_vel_max` が無い）。
- [ ] **Step 3: 実装する**
  - `GammaModel::Update` の車輪の計算を、実ファームの `Controller::BuildWheel` と同じにする: `CalcVel` に渡す旋回速度に `chassis_rot_sign` を掛ける。旋回分 `rot_raw = chassis_rot_sign × wz × body_d / wheel_d` を 4 輪から引いて並進分を出し、`rot = clamp(rot_raw, ±wheel_vel_max)`、`budget = wheel_vel_max − |rot|`、並進分の最大が `budget` を超えたら並進分だけを `budget / 最大` 倍して、`wheel[i] = rot + 並進分[i]`。胴体の向きの積分（`UpdateFromChassisRate`）には符号を掛けない。
  - `gamma_fake_node.cpp` の `LoadConfig`: `chassis.rot_sign`、`wheel.vel_max` を必須で読む。
  - `config/gamma.yaml`: `chassis.spin_speed` 2.0 → 4.0、`chassis.rot_sign: -1.0`、`wheel.vel_max: 24.0`。コメントに、対になるファームの定数名を書く。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_sim`）
- [ ] **Step 5: README を直す**: 定数の表や説明に `spin_speed` の値、定数の一覧があれば合わせる（テンプレートの章立ては変えない）。
- [ ] **Step 6: Commit**（メッセージ: `偽ファームの定数を実ファームに合わせる（無限回転 4.0、旋回の符号、車輪の上限）`）

### Task 2: `GammaModel` に IMU を受ける口を足す（rabbits_sim）

**Files:**
- Modify: `include/rabbits_sim/gamma_model.hpp`、`src/gamma_model.cpp`
- Modify: `test/test_gamma_model.cpp`

**Interfaces:**
- Produces（`GammaModel` の public に足す）:
  ```cpp
  // IMU の姿勢と、その計測時刻の首の実角を渡す。次の Update() で 1 回だけ使う。
  // 渡している間は、実ファームと同じく、安定化モードが入っていれば胴体の向きを IMU から取る
  void SetImu(const rabcl::Attitude & attitude, const rabcl::NeckAngles & neck);
  // IMU が途絶えた。次に SetImu() を呼ぶまで、旋回速度の積分に戻る
  void ClearImu();
  ```
- 安定化モード（`MODE_STABILIZE`）の値を `SetMode` で覚える。既定は 1（実ファームと同じ）。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_gamma_model.cpp`。どれも 10 ms 刻みで `Update`）
  - `ImuDrivesBodyYawDuringInfiniteRotation`: 無限回転 + 首 Yaw の指令 0。毎ティック `SetImu`（ヨーは 3.0 rad/s で増やす、首 0）。1 秒後の首 Yaw の角度が −3.0（誤差 0.05）。積分の値（−4.0）にならない。
  - `ImuStartDoesNotJumpNeck`: 無限回転で 0.5 秒、IMU 無しで回す。次のティックで `SetImu`（ヨー −1.0、首 0）を渡す。首 Yaw の角度が、直前のティックから 0.01 rad 以上跳ばない。
  - `StabilizeOffIgnoresImu`: `SetMode({MODE_STABILIZE, 0})`。`ImuDrivesBodyYawDuringInfiniteRotation` と同じ入力で、1 秒後の首 Yaw の角度が −4.0（積分の値。誤差 0.05）。
  - `ImuPitchIsSubtractedFromNeckPitch`: 首 Pitch の指令 0.10。`SetImu`（ピッチ 0.05、首 Pitch 0.02）。首 Pitch の角度が 0.07（胴体のピッチ = 0.05 − 0.02）。
  - `ClearImuFallsBackToIntegration`: IMU ありで 0.5 秒、`ClearImu()` のあと 0.5 秒。切り替えのティックで首 Yaw が 0.05 rad 以上跳ばず、そのあとは 1 ティックにつき −0.04 rad（4.0 rad/s × 10 ms）ずつ動く。
  - `ImuIsUsedOncePerSample`: `SetImu` を 1 回だけ呼んで 10 ティック回す。首 Yaw の角度が 10 ティックの間変わらない（積分に戻らない、同じサンプルを二度使わない）。
  - `ImuDoesNotMoveYawOnNormalRotation`: 無限回転なし + `wz` = 1.0。`SetImu` のヨーを変えても首 Yaw の角度が指令のまま（普通の旋回では首は胴体と一緒に回る）。
  - `ErrorFlagFollowsImu`: `SetImu` を渡した次の `Update` のあと `error_flags()` の `ERROR_IMU_INVALID` が 0、`ClearImu()` のあとは 1。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_sim`）
  Expected: コンパイルエラー（`SetImu` が無い）。
- [ ] **Step 3: 実装する**。`Update` の胴体の向きの所を、実ファームの `Controller`（`control.cpp` の「胴体の向き」の節）と同じ分岐にする: `use_imu = IMU を受けている && stabilize != 0`。`use_imu` が偽 → 真に変わったティックで `attitude_.AnchorImu`。`use_imu` で新しいサンプルがあれば `attitude_.UpdateFromImu`。`use_imu` でなければ `attitude_.UpdateFromChassisRate(wz, dt)`。ヘッダ冒頭のコメント「IMU は無い前提」を直す。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_sim`。既存のテストが 1 つも変わらずに通ること）
- [ ] **Step 5: Commit**（メッセージ: `GammaModel に IMU の姿勢を受ける口を足す`）

### Task 3: `GammaModel` を公開ライブラリにする（rabbits_sim）

**Files:**
- Create: `include/rabbits_sim/gamma_config.hpp`、`src/gamma_config.cpp`、`test/test_gamma_config.cpp`
- Modify: `CMakeLists.txt`、`src/gamma_fake_node.cpp`、`README.md`

**Interfaces:**
- Produces:
  ```cpp
  // rabbits_sim/gamma_config.hpp
  // ノードのパラメータ（config/gamma.yaml と、rabbits_description の config/gamma_linkage.yaml）から GammaConfig を作る。
  // 足りない、型が違うときは std::invalid_argument（what() にパラメータ名と、渡す yaml）
  GammaConfig LoadGammaConfig(rclcpp::Node & node);
  ```
- ほかのパッケージからは `find_package(rabbits_sim REQUIRED)` と `rabbits_sim::rabbits_sim_model` で使う。入っているのは `gamma_model.cpp` と `gamma_config.cpp`。擬似端末（`pty_link`）と `FakeFirmware` は公開しない（今までどおり `rabbits_sim_lib`、STATIC）。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_gamma_config.cpp`。`rclcpp::NodeOptions().parameter_overrides(...)` でパラメータを入れたノードを作る。脚リンクの寸法は、rabbits_description のテストと同じ値を入れる）
  - `LoadsAllFields`: 全部入れる。`spin_speed` 4.0、`chassis_rot_sign` −1.0、`wheel_vel_max` 24.0、`leg_ramp_rate` 4.0、`pitch_min` / `pitch_max`、`wheel_d`、`body_d`、`watchdog_s` が入れた値になる。
  - `MissingParameterThrowsWithName`: `chassis.rot_sign` だけ抜く。`std::invalid_argument` で、`what()` に `chassis.rot_sign` が入っている。
  - `WrongTypeThrowsWithName`: `wheel.vel_max` に文字列。`std::invalid_argument` で、`what()` に `wheel.vel_max`。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_sim`）
  Expected: コンパイルエラー（`gamma_config.hpp` が無い）。
- [ ] **Step 3: 実装する**
  - `gamma_fake_node.cpp` の `LoadConfig` と `Require` を `src/gamma_config.cpp` へ移し、ノードは `LoadGammaConfig(*this)` を呼んで、例外を今までと同じエラーログ（→ 終了コード 1）にする。
  - `CMakeLists.txt`: `add_library(rabbits_sim_model SHARED src/gamma_model.cpp src/gamma_config.cpp)`。include は `BUILD_INTERFACE` / `INSTALL_INTERFACE`。`install(TARGETS rabbits_sim_model EXPORT export_rabbits_sim ...)`、`install(DIRECTORY include/ DESTINATION include)`、`ament_export_targets(export_rabbits_sim HAS_LIBRARY_TARGET)`、`ament_export_dependencies(rclcpp rabcl rabbits_description)`（rabbits_description の `CMakeLists.txt` と同じ形）。`rabbits_sim_lib` は `rabbits_sim_model` にリンクする。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_sim`）
- [ ] **Step 5: 偽ファームが今までどおり動くことを確かめる**: `ros2 launch rabbits_bringup gamma_sim.launch.py`（rviz なしの引数があれば付ける）を 10 秒動かし、`/joint_states` が約 100 Hz で出ること、`gamma_fake_node` がエラーを出さないこと。
- [ ] **Step 6: README を直す**: テンプレートの「置くもの」の表に、公開するライブラリ（`rabbits_sim_model`）の行を足す。
- [ ] **Step 7: Commit**（メッセージ: `GammaModel を公開ライブラリにする`）

### Task 4: 単色のモデル（rabbits_description）

**Files:**
- Modify: `urdf/common/materials.xacro`、`README.md`

**Interfaces:**
- Produces: xacro の引数 `tint`（既定は空）。`tint:="R G B"`（0〜1 の 3 つ）を付けると、`rabbits_` で始まる材質が全部その色（アルファ 1.0）になる。空なら今までどおり。

- [ ] **Step 1: 今の出力を取っておく**: `xacro urdf/gamma/gamma.xacro > <スクラッチ>/gamma-before.urdf`、proto1 の xacro も同じく取る。
- [ ] **Step 2: 実装する**: `materials.xacro` の先頭で `<xacro:arg name="tint" default="" />` を宣言し、各材質の `rgba` を、`tint` が空でなければ `"<tint> 1.0"` にする（マクロ 1 つにまとめる）。メッシュは STL で色を持たないので、材質だけで足りる。
- [ ] **Step 3: 確かめる**
  - 引数なしの出力が Step 1 と 1 バイトも違わない（gamma、proto1 とも。`diff`）。
  - `xacro urdf/gamma/gamma.xacro tint:="0.29 0.66 1.0"` の `<color rgba=` の行が、全部 `0.29 0.66 1.0 1.0`。
  - `WS_TEST rabbits_description` が通る。
- [ ] **Step 4: README を直す**: xacro の引数の説明に `tint` を足す（テンプレートの該当する表）。
- [ ] **Step 5: Commit**（メッセージ: `gamma.xacro を 1 色で描く引数 tint を足す`）

### Task 5: `RefSimulator`（rabbits_gui、core）

**Files:**
- Create: `include/rabbits_gui/types/ref_types.hpp`、`include/rabbits_gui/core/ref_simulator.hpp`、`src/core/ref_simulator.cpp`、`test/test_ref_simulator.cpp`
- Modify: `CMakeLists.txt`、`package.xml`、`.repos`

**Interfaces:**
- Consumes: `rabbits_sim::GammaModel`、`rabbits_sim::GammaConfig`（Task 1〜3）、`rabbits_gui::Span`
- Produces:
  ```cpp
  // types/ref_types.hpp
  struct RefCommand            // reference_command 1 つ分（共通プロトコルの下りの構造体にしたもの）
  {
    rabcl::protocol::ChassisVel chassis_vel;
    rabcl::protocol::BodyPose body_pose;
    std::vector<rabcl::protocol::JointCmd> joint_cmds;
    std::vector<rabcl::protocol::ModeCmd> modes;
  };
  struct RefTick               // 1 ティック分の出力
  {
    int64_t t_ns;
    std::vector<rabcl::protocol::MotorCommand> commands;
  };
  struct RefConfig
  {
    rabbits_sim::GammaConfig model;
    int64_t tick_ns = 10'000'000;             // 100 Hz
    int64_t reference_gap_ns = 500'000'000;   // 最後の reference_command からこれを超えたら、ティックを回さない
    int64_t imu_timeout_ns = 500'000'000;     // 最後の IMU からこれを超えたら、IMU 無しとして扱う
  };

  // core/ref_simulator.hpp
  class RefSimulator
  {
  public:
    // start_ns: 再生用 bag の始点。ティックは start_ns + k × tick_ns（k ≧ 1）。モデルに渡す時刻は start_ns からの秒
    // alive: 機体が生きていた区間。区間の始点を越えるたびに、モデルを作り直す（復電のコールドスタート）
    RefSimulator(const RefConfig & config, int64_t start_ns, const std::vector<Span> & alive);
    // どれも時刻の昇順で呼ぶ
    void OnReference(int64_t t_ns, const RefCommand & command);
    void OnNeck(int64_t t_ns, float yaw, float pitch);            // joint_states の首の実角
    void OnImu(int64_t t_ns, const rabcl::Attitude & attitude);   // そのときの首の実角と組にして覚える
    // t_ns 以前のティックを全部進め、出力を out の末尾に足す
    void AdvanceTo(int64_t t_ns, std::vector<RefTick> & out);
  };
  ```
- 1 ティックの手順（時刻 T）: ① T が新しい「生きていた区間」の始点以降に入ったら、モデルを作り直す（`OnReference` / `OnNeck` / `OnImu` でも同じ判定をして、区間に入った最初の呼び出しで作り直す）。② `reference_command` をまだ受けていない、または T − 最後の受信 > `reference_gap_ns` なら、何もしない。③ 前のティックのあとに IMU が届いていれば `SetImu`、T − 最後の IMU > `imu_timeout_ns`（または 1 度も無い）なら `ClearImu`。④ `Update((T − start_ns) 秒, 前に回したティックからの秒)`。⑤ `GetMotorCommands` を `RefTick` にする。
- `OnReference` は、モデルに `SetChassisVel`、`SetBodyPose`、`SetJointCmd`（要素ごと）、`SetMode`（要素ごと）、`OnCommandReceived((t_ns − start_ns) 秒)` の順で渡す。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_ref_simulator.cpp`。`GammaConfig` は rabbits_sim の `config/gamma.yaml` と同じ値を手で入れたフィクスチャ。`reference_command` は 10 ms ごと、ティックの 5 ms 前に入れる）
  - `NoTicksBeforeFirstReference`: 何も渡さずに `AdvanceTo(start + 1 s)`。出力 0 件。
  - `TicksOnGridOfBagTime`: 1 秒分の `reference_command`。出力は 100 件で、`t_ns` が `start + k × 10 ms` に乗っている。
  - `MatchesGammaModelRunDirectly`: 車高 0.75 と `vx` 0.5 を 2 秒。同じ呼び出しを直接した `GammaModel` の `GetMotorCommands` と、全ティックで一致する（個数、`id`、`position`、`velocity`）。
  - `StopsAfterReferenceGap`: 1 秒分入れて 2 秒空け、また 1 秒分。最後の受信から 0.5 秒を超えた時刻のティックが無く、再開後はまた出る。
  - `ModelRestartsAtAliveSpan`: `alive` = [start, start + 2 s]、[start + 5 s, start + 8 s]。車高 0.75 を 8 秒流し続ける。start + 5 s の直前のティックでは脚の指令が目標に着いていて、start + 5 s から 20 ms 以内のティックに入っている脚の指令は 0.1 rad 以下に戻っている。
  - `ImuDrivesNeckYawDuringInfiniteRotation`: `chassis` モード 1、`stabilize` モード 1、首 Yaw の指令 0。IMU のヨーを 3.0 rad/s で増やして 10 ms ごとに渡す（首 0）。1 秒後の首 Yaw の指令が −3.0（誤差 0.05）で、−4.0 にならない。
  - `ImuTimeoutFallsBackToIntegration`: 上と同じで、1 秒で IMU を止める。1.5 秒を過ぎたティックから、首 Yaw の指令が 1 ティックにつき −0.04 rad ずつ動く。切り替えで 0.05 rad 以上跳ばない。
  - `NeckAngleAtImuTimeIsUsed`: `OnNeck(yaw 0.5)` → `OnImu(yaw 0.5)` → `OnNeck(yaw 0.9)` の順。無限回転中の首 Yaw の指令が、胴体のヨー 0.0（= 0.5 − 0.5）に対する値になる（0.9 を引かない）。
  - `TimeIsRelativeToStart`: `start_ns` = 1'796'000'000'000'000'000。`vx` 0.5 を 3 秒。全ティックで車輪の速度が 0 でない（途絶の判定に入らない）。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
  Expected: コンパイルエラー（`ref_simulator.hpp` が無い）。
- [ ] **Step 3: 実装する**。`CMakeLists.txt`: `find_package(rabbits_sim REQUIRED)`、`rabbits_gui_core` に `src/core/ref_simulator.cpp` を足し、`rabbits_sim::rabbits_sim_model` にリンク。`package.xml` に `<depend>rabbits_sim</depend>`。`.repos` に rabbits_sim を足す。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`）
- [ ] **Step 5: Commit**（メッセージ: `RefSimulator を足す（bag の時刻で偽ファームのモデルを回す）`）

### Task 6: 焼き込みに Ref を足す（rabbits_gui）

**Files:**
- Create: `include/rabbits_gui/node/ref_addon.hpp`、`src/node/ref_addon.cpp`、`test/test_ref_addon.cpp`
- Modify: `include/rabbits_gui/types/replay_types.hpp`、`include/rabbits_gui/core/replay_bake.hpp`、`src/core/replay_bake.cpp`、`src/core/replay_index.cpp`、`src/node/replay_bake_node.cpp`
- Modify: `test/test_replay_bake.cpp`、`test/test_replay_index.cpp`、`CMakeLists.txt`、`package.xml`、`.repos`、`README.md`

**Interfaces:**
- Consumes: `RefSimulator`（Task 5）、`rabbits_sim::LoadGammaConfig`（Task 3）、rabcl_ros2 の `Convert::ReferenceIsConsistent` / `ReferenceToChassisVel` / `ReferenceToBodyPose` / `ReferenceToJointCmds` / `ReferenceToModes` / `MotorCommandsToMsg`
- Produces:
  ```cpp
  // types/replay_types.hpp
  struct AddedTopic { std::string name; std::string type; };      // 例: {"/reference/motor_commands", "sensor_msgs/msg/JointState"}
  struct AddedMessage { std::string topic; int64_t t_ns; std::vector<uint8_t> cdr; };
  // ReplayIndex: BAKE_VERSION を 2 に。std::string params_hash; を足す（YAML のキーも同じ名前）
  // BakeOptions: std::string params_hash; を足す（索引に書く。前の索引と違えば作り直す）

  // core/replay_bake.hpp
  // 焼き込みの 2 回目の読みに付いて、メッセージを足す部品。core は中身を知らない
  class BakeAddon
  {
  public:
    virtual ~BakeAddon() = default;
    virtual std::vector<AddedTopic> Topics() const = 0;
    virtual void Begin(const ScanResult & scan) = 0;                       // 2 回目の読みの前に 1 回
    // 残すメッセージごとに、それを書く前に呼ぶ。足すメッセージ（時刻はそのメッセージ以前）を out に入れる
    virtual void OnMessage(
      const std::string & topic, int64_t t_ns, const std::vector<uint8_t> & cdr,
      std::vector<AddedMessage> & out) = 0;
    virtual void End(int64_t end_ns, std::vector<AddedMessage> & out) = 0;  // 最後のメッセージのあとに 1 回
  };
  BakeReport RunBake(
    const BakeOptions & options, const std::function<bool()> & cancelled = nullptr,
    const std::vector<BakeAddon *> & addons = {});

  // node/ref_addon.hpp
  struct RefAddonConfig
  {
    RefConfig ref;
    std::vector<std::string> joints;   // 関節番号順の関節名（rabbits_bridge の config の joints）
    std::vector<std::string> modes;    // モード番号順のモード名（同 modes）
    std::string reference_topic = "/reference_command";
    std::string imu_topic = "/imu/data";
    std::string joint_states_topic = "/joint_states";
    std::string output_topic = "/reference/motor_commands";
    std::string yaw_joint = "yaw_joint";
    std::string pitch_joint = "pitch_joint";
  };
  class RefAddon : public BakeAddon { public: explicit RefAddon(const RefAddonConfig & config); ... };
  ```
- `replay_bake` のパラメータに足すもの: `ref`（bool、既定 true）、`joints`、`modes`（文字列の配列）、偽ファームの定数（`LoadGammaConfig` が読む名前そのまま）。`ref` が true で定数や `joints` / `modes` が足りなければ、パラメータ名と「Ref なしで作るなら `ref:=false`」をエラーに出して終了コード 1。
- 足すメッセージは `sensor_msgs/msg/JointState`。`header.stamp` と受信時刻はティックの時刻、`name` は `joints` から引く。メッセージの定義と QoS は、元の bag の同じ型のトピック（`/motor_commands`）から写す。無ければ定義なしで作る。
- `params_hash`: ノードの全パラメータ（`bag`、`output`、`force`、`use_sim_time` を除く）を名前順に `名前=値\n` と並べた文字列の FNV-1a 64 bit を 16 進 16 桁にしたもの。`ref` が false なら、その旨だけが入る（定数は読まない）。

- [ ] **Step 1: 失敗するテストを書く**
  - `test/test_replay_index.cpp`: `SavesAndLoadsParamsHash`。`MissingParamsHashIsRejected`（キーが無い YAML は nullopt）。
  - `test/test_replay_bake.cpp`（テスト用の `BakeAddon` を 1 つ書く。受けたメッセージを数え、決めた時刻のメッセージを足す）:
    - `AddonTopicIsCreated`: 出力の bag に、足したトピックが型つきである。
    - `AddonMessagesAreInTimeOrder`: 出力を頭から読むと、足したメッセージを含めて受信時刻が昇順。
    - `AddonSeesOnlyKeptMessages`: 時計の飛びより前のメッセージは `OnMessage` に来ない。`Begin` に渡る `scan.start_ns` が飛びの直後。
    - `AddonEndCanAddMessages`: `End` で足したメッセージが、出力の末尾にある。
    - `ParamsHashMismatchRebakes`: 同じ bag を `params_hash` "a" で焼き、"b" で焼き直すと `BAKED`。同じ "a" なら `UP_TO_DATE`。
    - `OldVersionIndexRebakes`: 索引の `bake_version` を 1 に書き換えると `BAKED`。
    - 既存のテストは、`addons` を渡さない形のまま全部通ること。
  - `test/test_ref_addon.cpp`（`rclcpp::Serialization` でメッセージを CDR にして `OnMessage` に渡す。フィクスチャは Task 5 と同じ定数、`joints` / `modes` は rabbits_bridge の `config/gamma.yaml` と同じ並び）:
    - `WritesMotorCommandsAt100Hz`: `reference_command` を 10 ms ごとに 1 秒。出力は約 100 件、トピック `/reference/motor_commands`、復号すると `name` に車輪 4 つと脚 4 つの関節名があり、`header.stamp` が `t_ns` と同じ。
    - `InconsistentReferenceIsDropped`: `joint_name` 2 つに `joint_position` 1 つのメッセージだけを流す。出力 0 件、例外なし。
    - `UnknownNamesAreSkipped`: `joint_name` に `no_such_joint`、`mode_name` に `no_such_mode` を混ぜる。知っている分だけ使われ、例外なし。
    - `ImuQuaternionIsInverseOfConvert`: `Convert::ImuToMsg` にヨー 0.3 / ロール −0.1 / ピッチ 0.2 を通した四元数を戻すと、同じ 3 つになる（誤差 1e-5）。
    - `InvalidQuaternionIsIgnored`: 四元数が全部 0 の IMU と、NaN の IMU を流し続ける。無限回転中の首 Yaw の指令が、IMU を流さないときと同じ（積分の値）。
    - `NeckAnglesComeFromJointStates`: `joint_states` の `yaw_joint` / `pitch_joint` を首の実角として使う（`RefSimulator` の `NeckAngleAtImuTimeIsUsed` と同じ入力を、メッセージで）。
    - `OtherTopicsAreIgnored`: 知らないトピックの、型の合わないバイト列を渡しても例外なし。
    - `NoReferenceStillBakes`: `reference_command` の無い bag を `RunBake` に `RefAddon` 付きで通す。成功し、`/reference/motor_commands` は 0 件で、トピックはある。
    - `BakeAddsReferenceTopic`: `reference_command` を 2 秒分入れた bag を `RunBake` に通す。出力の `/reference/motor_commands` が 190〜200 件。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
  Expected: コンパイルエラー（`BakeAddon`、`RefAddon`、`params_hash` が無い）。
- [ ] **Step 3: 実装する**
  - `replay_bake.cpp`: 2 回目の読みで、`addons` の `Topics()` を出力に作り、`Begin` → 残すメッセージごとに `OnMessage`（返ってきた分を時刻順に書いてから、元のメッセージを書く）→ `End`。`report.messages_written` は、足した分も数える。`UP_TO_DATE` の条件に `params_hash` の一致を足す。
  - `ref_addon.cpp`: `reference_command` → `Convert` で `RefCommand` にして `OnReference`。`joint_states` → 首 2 つの角度を `OnNeck`。`imu/data` → 四元数のノルムが 0.5〜1.5 の外、または NaN なら捨て、`tf2::Matrix3x3::getRPY` で `rabcl::Attitude` にして `OnImu`。どのメッセージでも先に `AdvanceTo(t_ns)` を呼び、出たティックを `Convert::MotorCommandsToMsg` で `JointState` にして CDR にする。`End` で `AdvanceTo(end_ns)`。
  - `replay_bake_node.cpp`: パラメータを読み、`ref` が true なら `RefAddon` を作って `RunBake` に渡す。ログに、足したメッセージの数を出す。
  - `CMakeLists.txt`: `find_package(rabcl_ros2 REQUIRED)`。`RefAddon` は `rabbits_gui_core` とは別のライブラリ（`rabbits_gui_bake`、STATIC）に入れ、`replay_bake` と `test_ref_addon` がリンクする。`package.xml` に `<depend>rabcl_ros2</depend>`。`.repos` に rabcl_ros2 を足す。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`。リンターを含めて失敗 0）
- [ ] **Step 5: README を直す**: インターフェースの `replay_bake` の表（パラメータ `ref`、`joints`、`modes`、偽ファームの定数。出力に `/reference/motor_commands`）、索引の表（`params_hash`）、「使い方」の手で起動するコマンド（`ref:=false` を付ける。Ref つきは rabbits_bringup の launch を使う、と 1 文）、「運用上の注意」（定数を変えると自動で作り直す）。
- [ ] **Step 6: Commit**（メッセージ: `焼き込みに Ref（/reference/motor_commands）を足す`）

### Task 7: 再生の launch から、焼き込みに定数を渡す（rabbits_bringup）

**Files:**
- Modify: `launch/gamma_replay.launch.py`、`README.md`

**Interfaces:**
- Consumes: `replay_bake` のパラメータ（Task 6）
- `replay_bake` に渡すもの: rabbits_sim の `config/gamma.yaml` の `gamma_fake_node` の下（`link_path` と `tick_hz` を除く）、rabbits_description の `config/gamma_linkage.yaml`（ファイルのまま）、rabbits_bridge の `config/gamma.yaml` の `robot_bridge` の下から `joints` と `modes` だけ。launch が `yaml.safe_load` で読み、辞書で渡す。3 つのファイル自体は変えない。

- [ ] **Step 1: 実装する**（launch の冒頭の説明も合わせる）
- [ ] **Step 2: 確かめる**
  - `WS_TEST rabbits_bringup`（flake8、pep257 を含めて失敗 0）。
  - `ros2 launch rabbits_bringup gamma_replay.launch.py bag:=bag/20261203-000057` を画面用のコンテナで起動する。ログに `baked`（前の版の再生用 bag を作り直す）が出て、焼き込みが 30 秒以内に終わる。
  - `ros2 bag info bag/20261203-000057.replay` に `/reference/motor_commands` があり、件数が「`reference_command` が流れていた秒数 × 100」の ±2 % に入る。
  - もう一度起動すると `up to date`。rabbits_sim の `config/gamma.yaml` の値を 1 つ変えて（install 側に反映して）起動すると `baked`。変えた値は戻す。
- [ ] **Step 3: README を直す**: `gamma_replay.launch.py` の説明に、Ref を足すことと、使う 3 つの設定ファイルを書く。
- [ ] **Step 4: Commit**（メッセージ: `再生の launch から焼き込みに偽ファームの定数を渡す`）

### Task 8: Ref の 1 体を画面に出す（rabbits_gui）

**Files:**
- Modify: `launch/gamma_replay_view.launch.py`、`rviz/gamma_replay.rviz`、`README.md`、`images/gamma_replay.png`
- Modify: `docs/superpowers/specs/2026-12-05-bag-replay-viewer-design.md`（実装で決まった所を合わせる）

**Interfaces:**
- Consumes: 再生用 bag の `/reference/motor_commands`（Task 6）、xacro の引数 `tint`（Task 4）
- launch に足す 1 組（名前空間 `reference`）: `linkage_state_publisher`（`motor_joint_states` を `/reference/motor_commands` にリマップ、`base_frame` = `reference/base_link`、`publish_footprint` = true）と `robot_state_publisher`（`frame_prefix` = `reference/`、`robot_description` は `tint` 付きの xacro）。`use_sim_time` はほかと同じく付く。
- rviz 設定に足す表示: RobotModel「Reference」（`Description Topic` = `/reference/robot_description`、`TF Prefix` = `reference`）。Displays の並びは Reference → Command → Actual。

- [ ] **Step 1: 実装する**（launch と rviz 設定）
- [ ] **Step 2: 色と透け方の候補を撮る**（12-03 の bag、左リーンの場面と、Space の直後）: ① 水色 `0.29 0.66 1.0`・アルファ 0.5、② 同じ色・アルファ 1.0 で Cmd を半透明、③ 白に近い灰 `0.85 0.85 0.9`・アルファ 0.5。`SHOT t8-a` / `t8-b` / `t8-c`。**ユーザーに見せて、1 つ選んでもらう。**
- [ ] **Step 3: 設計書 11 節の確認**（12-03 の bag。値は TF から読む。`tf2_echo base_footprint <モデル>/yaw_link` など）
  - 立って止まっている場面で、Ref と Cmd の脚 4 本の指令の差が 0.02 rad 以内。
  - Space を 3 回使ったあとの止まっている場面（区間の頭から 105〜130 秒）で、Ref と Cmd の首 Yaw の向きの差が 2° 以内。
  - 左リーン中、Ref と Cmd の脚の指令の差が 0.02 rad 以内。
  - 生きていた区間の中で、先へ 100 秒、戻って 90 秒と飛び、どちらも 1 秒以内に Ref が正しい姿になる（飛ぶ前の姿を引きずらない）。
  - 機体が止まっていた区間へ飛ぶと、Ref だけが色つきで出る（Cmd と Act は白）。
- [ ] **Step 4: 12-01 の bag**: 焼き込みと再生が通る。復電のジャンプ先 3 つのそれぞれで、Ref の脚が最低車高から上がり始める。
- [ ] **Step 5: Review Focus の画面の確認**
  - 12-01 の bag で、無限回転中の Ref と Cmd の車輪の指令の差（向きと速さ）を数字で控える（README に書く材料）。
  - `20261205-192222` で、3 体が出て、左右のリーンで Ref / Cmd / Act が同じ側に傾く。
  - `reference_command` を除いて作った小さい bag（`ros2 bag record` の代わりに、`ros2 bag convert` か `--topics` を絞った再生 + 記録で作る。スクラッチに置く）で、Ref が出ず、ほかは今までどおり。エラーが出続けない。
- [ ] **Step 6: README を直す**: インターフェース（launch が起動するもの、入力に `/reference/motor_commands`）、「画面の見方」に Ref / Cmd / Act の見分け方の行、「運用上の注意」に、Ref は今の偽ファームの定数で計算すること（古いファームで記録した bag では、その分が差に見える）、Ref の胴体の向きは実測を使うこと、止まっていた区間では Ref だけが出ること。スクリーンショットを 3 体の画面に差し替える。
- [ ] **Step 7: 設計書を合わせる**: 7 節（`ref` パラメータ、`BakeAddon` の分け方は書かない。パラメータのハッシュの決まりだけ）、8.5 節（公開するライブラリの名前、`SetImu` / `ClearImu`）、8.6 節（`tint` の実現方法）、9.5 節（Ref の色と透け方）。
- [ ] **Step 8: Commit**（メッセージ: `bag の再生に Ref の 1 体を足す`）と、4 リポジトリの push（依存の順。CI を 1 つずつ確かめる）
