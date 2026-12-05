# rosbag の再生ビューア 5 段目（床の上の移動と軌跡）実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** bag の再生の画面で、機体が床の上を動いて見えるようにし、直近 20 秒の軌跡を線で出す。

**Architecture:** 焼き込み（`replay_bake`）が、bag を頭から通しながら、車輪 4 つの実測の角速度と IMU のヨーからオドメトリを積分し、`odom → base_position → base_footprint` の TF を再生用 bag の `/tf` に足す。再生時は、rviz の固定フレームを `odom` にして、jsk の TFTrajectory で `base_footprint` の軌跡を描く。位置の積分は焼き込みで済ませるので、どこへシークしても、その時刻の位置がすぐ出る。車輪 → 車体速度の計算は、rabcl の `OmniDrive` に `CalcVel` の逆として足す。

**Tech Stack:** ROS 2 Jazzy、C++17、ament_cmake、gtest、rosbag2_cpp、tf2、jsk_rviz_plugins 3.0.2（TFTrajectory。実行時のみ）

**Spec:** `rabbits_ws/src/rabbits_gui/docs/superpowers/specs/2026-12-05-bag-replay-viewer-design.md`（この計画は 10 節の 5 段目。7 節の 3、8.4 節、9.3 節の TFTrajectory の行、9.5 節、11 節）

## Global Constraints

2 段目の計画（同じフォルダの `2026-12-05-bag-replay-viewer-stage2.md`）の Global Constraints を、そのまま守る（コミットと push の承認、個人情報の検査、C++ の書き方、名前空間の別名の禁止、`types/` `core/` `node/` `panel/` の分け方、jsk にビルド時に依存させない、README のテンプレート、`WS_TEST <pkg>` と `SHOT <名前>` の意味）。この段で足す決まり:

- 触るリポジトリは 3 つ。rabcl → rabbits_gui → rabbits_bringup。各リポジトリの CI は依存先の `main` を取ってくるので、**push はこの順**にする。
- rabcl に機体の値（`WHEEL_SIGN`、旋回の符号、車輪径）を入れない。符号は焼き込みの側で、偽ファームの定数（rabbits_sim の `config/gamma.yaml` の `wheel.sign`、`chassis.rot_sign`、`wheel.wheel_d`、`wheel.body_d`）から掛ける。同じ値を焼き込み専用のパラメータとして二重に持たない。
- ファームウェア、rabbits_sim、rabbits_description、rabbits_bridge は変えない。Pi には何も上げない（`gamma.repos` の rabcl の版も進めない。gamma_turret_fw の submodule と同じコミットに保つ）。
- `core/` は rclcpp にも ROS のメッセージにも触れない。bag のメッセージを復号する所は `node/` に置く。
- 再生時のノードとパネルは、位置を積分しない。位置は再生用 bag の `/tf` を写すだけ。
- 既存の `rviz/gamma.rviz`、`launch/gamma_rviz.launch.py`、`imu_footprint_node` は変えない。
- Ref（4 段目）はやめた（再開しない。ユーザー決定）。この段では Ref に触れない。4 段目で作った「焼き込みにメッセージを足す仕組み」（`BakeAddon`、パラメータのハッシュ）だけを、rabbits_gui の stash「Ref の 3 体目（保留）: RefSimulator と、焼き込みへの組み込み」から取り出して使う。
- オドメトリは参考程度の精度でよい（車輪の滑りの補正はしない。設計書の非ゴール）。
- フレーム: `odom`（固定フレーム）→ `base_position`（位置だけ。向きは `odom` と同じ）→ `base_footprint`（向きだけ）。カメラは `base_position` を追う（位置だけ追い、機体が回っても画面は回らない）。
- 手元の bag（git 管理外、`rabbits_ws/bag/`）: `20261203-000057`（機体が生きていた区間は始点から 226.4〜391.1 秒。Space は区間の頭から 25.7〜28.4 秒、44.9〜48.3 秒、91.2〜99.3 秒）、`20261201-001923`（`firmware_reboot` が 3 回）、`20261205-192222`（生きていた区間は 0〜9 秒と 390〜472 秒。無限回転と走行は 450〜458 秒）。

## Review Focus

- **復電で IMU のヨーが 0 に戻る。** 向きが跳ばないこと。IMU が届き始めた時点の向きの推定に、IMU のヨーをつなぎ直す。→ Task 3 のテスト `ImuRestartDoesNotJumpHeading`。
- **`joint_states` が途切れる（電源断）。** 途切れの前後で位置が跳ばず、途切れている間の時間を積分しないこと。→ Task 3 のテスト `GapIsNotIntegrated`。
- **車輪の速度に NaN が入る、車輪の関節が `joint_states` に 4 つそろっていない。** そのメッセージでは積分せず、最後の位置を出す。落ちない。→ Task 3 のテスト `NanWheelIsSkipped`、Task 4 のテスト `MissingWheelJointIsSkipped`。
- **機体が止まっていた区間へシークする。** 最後の位置の TF が 10 Hz で出続け、モデルが表示から消えないこと。→ Task 3 のテスト `HoldsPoseWhileDead`、Task 6 の Step 4。
- **シークやループで時刻が戻る。** 軌跡に、古い線と、古い位置から新しい位置への直線が残らないこと。→ Task 6 の Step 2（パネルが軌跡の表示を入れ直す）と Step 4 の画面の確認。
- **前に作った再生用 bag（`/tf` が入っていない）。** 自動で作り直す。偽ファームの定数を変えたときも作り直す。→ Task 2 のテスト `OldVersionIndexRebakes`、`ParamsHashMismatchRebakes`。

---

### Task 1: 車輪 → 車体速度（rabcl）

**Files:**
- Modify: `include/rabcl/controller/omni_drive.hpp`、`src/controller/omni_drive.cpp`、`test/test_omni_drive.cpp`、`README.md`（部品の一覧に説明があれば）

**Interfaces:**
- Produces:
  ```cpp
  // 4 輪の角速度 [rad/s] から、車体の速度（vel_x, vel_y [m/s]、vel_z [rad/s]）を最小二乗で出す。
  // CalcVel（offset_rot = 0）の逆。4 輪が矛盾していても有限の値を返す
  void CalcBodyVel(
    double front_right, double front_left, double back_right, double back_left,
    double & vel_x, double & vel_y, double & vel_z) const;
  ```
- `CalcVel` の式は、車輪 i について `w_i = (2 / wheel_d) × (vel_x × sin φ_i + vel_y × cos φ_i) + vel_z × body_d / wheel_d`（φ = FR 1.25π、FL −1.25π、BR −0.25π、BL 0.25π）。3 つの列は直交するので、逆は `vel_x = Σ w_i sin φ_i × wheel_d / 4`、`vel_y = Σ w_i cos φ_i × wheel_d / 4`、`vel_z = (Σ w_i / 4) × wheel_d / body_d`。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_omni_drive.cpp`。`wheel_d` 0.075、`body_d` 0.328）
  - `CalcBodyVelInvertsForward` / `...Sideways` / `...Rotation` / `...Combined`: (0.5, 0, 0)、(0, −0.3, 0)、(0, 0, 2.0)、(0.4, −0.2, 1.5) を `CalcVel` に通した 4 輪を `CalcBodyVel` に入れると、元の 3 つに戻る（誤差 1e-9）。
  - `CalcBodyVelIsFiniteForInconsistentWheels`: (10, 0, 0, 0) を入れて、3 つとも有限。`vel_z` は `2.5 × wheel_d / body_d`。
  - `CalcBodyVelOfZeroIsZero`: 4 輪とも 0 で、3 つとも 0。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabcl`）
  Expected: コンパイルエラー（`CalcBodyVel` が無い）。
- [ ] **Step 3: 実装する**（上の式。`const` メンバ）
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabcl`）
- [ ] **Step 5: Commit**（メッセージ: `OmniDrive に車輪 → 車体速度（CalcBodyVel）を足す`）

### Task 2: 焼き込みにメッセージを足す仕組み（rabbits_gui）

**Files:**
- Modify（保留した作業から取り出す）: `include/rabbits_gui/types/replay_types.hpp`、`include/rabbits_gui/core/replay_bake.hpp`、`src/core/replay_bake.cpp`、`src/core/replay_index.cpp`、`test/test_replay_bake.cpp`、`test/test_replay_index.cpp`
- Modify: `README.md`

**Interfaces:**
- Produces（4 段目の計画の Task 6 にある形のまま）:
  ```cpp
  struct AddedTopic { std::string name; std::string type; };
  struct AddedMessage { std::string topic; int64_t t_ns; std::vector<uint8_t> cdr; };
  class BakeAddon   // Topics() / Begin(scan) / OnMessage(topic, t_ns, data, size, out) / End(end_ns, out)
  BakeReport RunBake(
    const BakeOptions & options, const std::function<bool()> & cancelled = nullptr,
    const std::vector<BakeAddon *> & addons = {});
  std::string HashParams(std::vector<std::pair<std::string, std::string>> name_values);
  // ReplayIndex::BAKE_VERSION = 2、ReplayIndex::params_hash、BakeOptions::params_hash、BakeReport::messages_added
  ```

- [ ] **Step 1: 取り出す**: `git checkout stash@{0} -- <上の 6 ファイル>`（stash の番号は `git stash list` で名前を見て確かめる）。`BAKE_VERSION` のコメントを「2: 焼き込みで足すトピック（`/tf`）が入った」に直す。
- [ ] **Step 2: テストが通ることを確かめる**（`WS_TEST rabbits_gui`）。このテストは 4 段目で、本体を壊すと落ちることを確かめてある（ハッシュを見ない、版を見ない）。
  Expected: 失敗 0。`test_replay_bake` 33 件、`test_replay_index` 11 件。
- [ ] **Step 3: README を直す**: 索引の表に `params_hash`、「運用上の注意」に、版かパラメータが変わると自動で作り直すこと。
- [ ] **Step 4: Commit**（メッセージ: `焼き込みにメッセージを足す仕組みと、パラメータのハッシュを足す`）

### Task 3: `OdometryIntegrator`（rabbits_gui、core）

**Files:**
- Create: `include/rabbits_gui/types/odometry_types.hpp`、`include/rabbits_gui/core/odometry_integrator.hpp`、`src/core/odometry_integrator.cpp`、`test/test_odometry_integrator.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `rabcl::OmniDrive::CalcBodyVel`（Task 1）
- Produces:
  ```cpp
  // types/odometry_types.hpp
  struct OdometryConfig
  {
    double wheel_d = 0.0;        // [m] 車輪径
    double body_d = 0.0;         // [m] 車輪の接地点の配置径
    double wheel_sign = 1.0;     // 車輪の回転向き（ファームの WHEEL_SIGN）
    double rot_sign = 1.0;       // ミキサーに渡す旋回速度の符号（ファームの CHASSIS_ROT_SIGN）
    int64_t max_step_ns = 100'000'000;     // 車輪の速度の間隔がこれを超えたら、その間は積分しない
    int64_t imu_timeout_ns = 500'000'000;  // 最後の IMU からこれを超えたら、車輪の旋回速度で向きを積分する
    int64_t hold_period_ns = 100'000'000;  // 車輪の速度が届かない間、最後の位置を出し続ける間隔
  };
  struct OdometryPose
  {
    int64_t t_ns;
    double x;    // [m] odom での位置
    double y;
    double yaw;  // [rad] odom での向き（−π〜π）
  };

  // core/odometry_integrator.hpp
  class OdometryIntegrator
  {
  public:
    // start_ns: 再生用 bag の始点。ここから、最初の車輪の速度が届くまでは、原点を出し続ける。
    // wheel_d、body_d が 0 以下なら std::invalid_argument
    OdometryIntegrator(const OdometryConfig & config, int64_t start_ns);
    // どれも時刻の昇順で呼ぶ
    void OnNeckYaw(int64_t t_ns, double yaw);   // 首 Yaw の実角
    void OnImuYaw(int64_t t_ns, double yaw);    // IMU のヨー（首の先にあるので、首 Yaw を引いて胴体の向きにする）
    // 車輪 4 つ（FR, FL, BR, BL）の実測の角速度 [rad/s]。位置を進めて、その時刻の位置を返す
    OdometryPose OnWheels(int64_t t_ns, const std::array<double, 4> & velocity);
    // 最後に位置を出した時刻（OnWheels の戻り値か、ここで足したもの。最初は start_ns）から hold_period_ns ごとに、
    // t_ns 以前のぶんの「最後の位置」を out に足す。車輪の速度が 10 ms ごとに届いている間は、何も足さない
    void HoldTo(int64_t t_ns, std::vector<OdometryPose> & out);
  };
  ```
- 決まり:
  - 始点は原点、向き 0。
  - 車体の速度: 車輪の速度に `wheel_sign` を掛けて `CalcBodyVel` に入れ、出てきた旋回速度に `rot_sign` を掛ける。並進は車体座標系（x 前、y 左）。
  - 向き: IMU が直近 `imu_timeout_ns` に届いていれば「IMU のヨー − そのときの首 Yaw + つなぎの量」。IMU が届き始めた（最初、または途絶から戻った）ときは、その時点の向きが変わらないように、つなぎの量を決め直す。届いていなければ、車輪から出した旋回速度を積分する。
  - 位置: 前の `OnWheels` からの時間 dt（`max_step_ns` を超えたら 0）で、`x += (vx cos θ − vy sin θ) dt`、`y += (vx sin θ + vy cos θ) dt`（θ は進めたあとの向き）。
  - 速度に NaN / inf があれば、そのメッセージでは位置も向きも進めない（時刻だけ進める）。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_odometry_integrator.cpp`。`wheel_d` 0.075、`body_d` 0.328。車輪の速度は `rabcl::OmniDrive::CalcVel` で作り、10 ms ごとに入れる）
  - `StartsAtOrigin`: 最初の `OnWheels` の戻り値が (0, 0, 0)。
  - `ForwardMovesAlongX`: (0.5, 0, 0) を 2 秒。x = 1.0（誤差 0.01）、y = 0、向き 0。
  - `SidewaysMovesAlongY`: (0, 0.3, 0) を 2 秒。y = 0.6、x = 0。
  - `RotationTurnsInPlaceWithoutImu`: (0, 0, 1.0) を 1 秒。向き 1.0（誤差 0.01）、位置は 1 mm 以内。
  - `ForwardAfterTurnMovesAlongNewHeading`: 旋回で向き π/2 にしてから前進 1 秒（0.5 m/s）。y = 0.5、x は 1 cm 以内。
  - `WheelSignAndRotSignAreApplied`: `wheel_sign` −1、`rot_sign` −1 の設定に、符号を掛けた車輪の速度（`−CalcVel(vx, vy, −wz)`）を入れると、符号なしのときと同じ軌跡になる。
  - `ImuHeadingIsUsedWhenFresh`: 車輪は旋回 1.0 rad/s、IMU のヨーは 0.5 rad/s で増やす（首 0）。1 秒後の向きが 0.5（IMU のほう）。
  - `NeckYawIsSubtractedFromImu`: 車輪は止まったまま、首 Yaw を −1.0 へ動かし、IMU のヨーは 0 のまま（頭は動かず、胴体が +1.0 回った）。向きが 1.0。
  - `ImuRestartDoesNotJumpHeading`: IMU ありで向き 1.2 まで回す。IMU を 1 秒止めたあと、ヨー 0.0 から届き始める。届き始めの前後で向きが 0.01 rad 以上跳ばない。
  - `ImuTimeoutFallsBackToWheels`: IMU を止めて 0.5 秒を過ぎたら、車輪の旋回速度で向きが進む。切り替えで跳ばない。
  - `GapIsNotIntegrated`: 前進 0.5 m/s を 1 秒、3 秒空けて、また 1 秒。x = 1.0（空いた 3 秒ぶんは進まない。誤差 0.02）。
  - `NanWheelIsSkipped`: 途中の 1 つを NaN にする。例外なし、位置は有限で、NaN のぶんだけ進みが少ない。
  - `HoldsPoseWhileDead`: 1 秒走ってから `HoldTo(+2 s)`。0.1 秒ごとに約 20 個、全部が最後の位置。車輪の速度が届いている間（`OnWheels` の直後の `HoldTo`）は 0 個。
  - `HoldsOriginBeforeFirstWheels`: 何も入れずに `HoldTo(start_ns + 1 s)`。原点が 10 個で、時刻が `start_ns + k × 0.1 s`。
  - `InvalidConfigThrows`: `wheel_d` 0 で `std::invalid_argument`。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
  Expected: コンパイルエラー（`odometry_integrator.hpp` が無い）。
- [ ] **Step 3: 実装する**。`rabbits_gui_core` に `src/core/odometry_integrator.cpp` を足し、`ament_target_dependencies` に rabcl を足す。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`）。向きのつなぎ直しと、途切れの扱いは、わざと壊してテストが落ちることも確かめる。
- [ ] **Step 5: Commit**（メッセージ: `OdometryIntegrator を足す（車輪と IMU から床の上の位置を積分する）`）

### Task 4: 焼き込みにオドメトリを足す（rabbits_gui）

**Files:**
- Create: `include/rabbits_gui/node/odometry_addon.hpp`、`src/node/odometry_addon.cpp`、`test/test_odometry_addon.cpp`
- Modify: `src/node/replay_bake_node.cpp`、`config/gamma.yaml`、`CMakeLists.txt`、`package.xml`、`README.md`

**Interfaces:**
- Consumes: `BakeAddon`、`HashParams`（Task 2）、`OdometryIntegrator`（Task 3）
- Produces:
  ```cpp
  struct OdometryAddonConfig
  {
    OdometryConfig odometry;
    std::vector<std::string> wheel_joints;   // FR, FL, BR, BL の順の関節名
    std::string yaw_joint = "yaw_joint";
    std::string joint_states_topic = "/joint_states";
    std::string imu_topic = "/imu/data";
    std::string output_topic = "/tf";
    std::string odom_frame = "odom";
    std::string position_frame = "base_position";
    std::string footprint_frame = "base_footprint";
  };
  class OdometryAddon : public BakeAddon { public: explicit OdometryAddon(const OdometryAddonConfig & config); ... };
  ```
- 足すメッセージ: `tf2_msgs/msg/TFMessage`。1 つのメッセージに `odom → base_position`（位置だけ）と `base_position → base_footprint`（ヨーだけ）の 2 つ。`header.stamp` と受信時刻は、元になった `joint_states` の時刻（止まっている間は 0.1 秒ごとの時刻）。
- `replay_bake` のパラメータに足すもの: `odom`（bool、既定 true）、`wheel.wheel_d`、`wheel.body_d`、`wheel.sign`、`chassis.rot_sign`（偽ファームの定数。rabbits_sim の `config/gamma.yaml` の値）、`wheel_joints`、`yaw_joint`（rabbits_gui の `config/gamma.yaml` の `replay_bake:` の節に置く）。`odom` が true で足りなければ、パラメータ名と「オドメトリなしで作るなら `odom:=false`」をエラーに出して終了コード 1。
- `params_hash`: ノードの全パラメータ（`bag`、`output`、`force`、`use_sim_time` などを除く）を `HashParams` に通したもの。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_odometry_addon.cpp`。`rclcpp::Serialization` でメッセージを CDR にして `OnMessage` に渡す）
  - `TopicIsTf`: `Topics()` が `/tf`、`tf2_msgs/msg/TFMessage`。
  - `WritesTwoTransformsPerJointState`: 前進の `joint_states` を 1 秒。足されたメッセージは `joint_states` と同じ数で、どれも 2 つの変換（`odom → base_position`、`base_position → base_footprint`）を持ち、`stamp` が `joint_states` の時刻。最後の `base_position` の x が 0.5 m/s × 1 秒に合う。
  - `PositionFrameHasNoRotationAndFootprintHasNoTranslation`: 旋回しながら前進する入力で、1 つ目の変換の回転が単位、2 つ目の並進が 0。
  - `WheelsAreLookedUpByName`: `joint_states` の並びを入れ替えても同じ結果。
  - `MissingWheelJointIsSkipped`: 車輪の関節が 3 つしか無い `joint_states`。例外なし、位置は進まず、TF は出る（最後の位置）。
  - `ImuYawAndNeckYawAreUsed`: Task 3 の `NeckYawIsSubtractedFromImu` と同じ入力を、メッセージで。
  - `InvalidQuaternionIsIgnored`: 四元数が全部 0 の IMU を流しても、流さないときと同じ向き。
  - `MalformedMessagesAreIgnored`: 壊れたバイト列を `joint_states` と `imu/data` に渡しても例外なし。
  - `HoldsPoseAfterJointStatesStop`: `joint_states` を 1 秒、そのあと別のトピックのメッセージだけを 2 秒ぶん流して `End`。止まっている間に、0.1 秒ごとの TF が約 20 個出る。
  - `BakeAddsTf`（`RunBake` に付ける）: `joint_states` を 2 秒入れた bag。出力に `/tf`（`tf2_msgs/msg/TFMessage`）があり、約 200 件。
- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
  Expected: コンパイルエラー（`odometry_addon.hpp` が無い）。
- [ ] **Step 3: 実装する**
  - `odometry_addon.cpp`: `joint_states` → 首 Yaw を `OnNeckYaw`、車輪 4 つの `velocity` を名前で引いて `OnWheels`（そろわなければ NaN を渡す）。`imu/data` → 四元数（ノルムが 0.5〜1.5 の外、NaN は捨てる）から `tf2::Matrix3x3::getRPY` でヨーを出して `OnImuYaw`。どのメッセージでも先に `HoldTo(t_ns)` を呼ぶ。`End` で `HoldTo(end_ns)`。
  - `replay_bake_node.cpp`: パラメータを読み、`odom` が true なら `OdometryAddon` を作って `RunBake` に渡す。`params_hash` を入れる。ログに、足したメッセージの数を出す。
  - `config/gamma.yaml` に `replay_bake:` の節（`wheel_joints`、`yaw_joint`）。
  - `CMakeLists.txt`: `find_package(tf2_msgs REQUIRED)`。`OdometryAddon` は `rabbits_gui_bake`（STATIC。`rabbits_gui_core` とは別）に入れ、`replay_bake` と `test_odometry_addon` がリンクする。`package.xml` に `<depend>tf2_msgs</depend>`。
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`。リンターを含めて失敗 0）
- [ ] **Step 5: README を直す**: `replay_bake` の表（パラメータ `odom`、定数、関節名。出力に `/tf`）、「使い方」の手で起動するコマンド（`odom:=false` を付ける。オドメトリつきは rabbits_bringup の launch を使う、と 1 文）。
- [ ] **Step 6: Commit**（メッセージ: `焼き込みにオドメトリ（/tf の odom → base_footprint）を足す`）

### Task 5: 再生の launch から、焼き込みに定数を渡す（rabbits_bringup）

**Files:**
- Modify: `launch/gamma_replay.launch.py`、`package.xml`、`README.md`

**Interfaces:**
- `replay_bake` に渡すもの: rabbits_sim の `config/gamma.yaml` の `gamma_fake_node` の下から `wheel`（`wheel_d`、`body_d`、`sign`）と `chassis.rot_sign` だけ、rabbits_gui の `config/gamma.yaml`（ファイルのまま。`replay_bake:` の節が届く）。launch が `yaml.safe_load` で読み、辞書で渡す。設定ファイル自体は変えない。

- [ ] **Step 1: 実装する**（launch の冒頭の説明も合わせる。`package.xml` に `<exec_depend>python3-yaml</exec_depend>`）
- [ ] **Step 2: 確かめる**
  - `WS_TEST rabbits_bringup`（flake8、pep257 を含めて失敗 0）。
  - 12-03 の bag で launch を起動する。ログに `baked` が出て（前の版の再生用 bag を作り直す）、30 秒以内に終わる。`ros2 bag info` に `/tf` があり、件数が「`joint_states` の数 + 止まっていた秒数 × 10」の ±2 % に入る。
  - もう一度起動すると `up to date`。
  - 数字で見る（`ros2 bag play` + `ros2 topic echo /tf`）: 区間の頭では原点。無限回転（区間の頭から 25.7〜28.4 秒）の前後で、位置の動きが 10 cm 以内、向きが回っている。区間の終わりの位置と向きを控える。
- [ ] **Step 3: README を直す**: `gamma_replay.launch.py` の説明に、オドメトリを足すことと、使う設定ファイルを書く。
- [ ] **Step 4: Commit**（メッセージ: `再生の launch から焼き込みにオドメトリの定数を渡す`）

### Task 6: 床の上の移動と軌跡を画面に出す（rabbits_gui）

**Files:**
- Modify: `rviz/gamma_replay.rviz`、`src/panel/playback_panel.cpp`、`include/rabbits_gui/panel/playback_panel.hpp`、`README.md`、`images/gamma_replay.png`
- Modify: `docs/superpowers/specs/2026-12-05-bag-replay-viewer-design.md`（実装で決まった所を合わせる）

**Interfaces:**
- Consumes: 再生用 bag の `/tf`（Task 4）
- rviz 設定: `Fixed Frame` を `odom`。視点（Orbit）の `Target Frame` を `base_position`。表示に `jsk_rviz_plugin/TFTrajectory`（名前「Trajectory」、`frame` = `base_footprint`、`duration` 20 秒、線の幅 0.01 m、色は黄 `255; 220; 0`）を足す。
- 再生パネル: 自分がシークしたとき（頭へ、前 / 次の復電、スライダー）と、`/clock` が 0.5 秒以上戻ったとき（ループ、外からのシーク）に、rviz の中のクラス `jsk_rviz_plugin/TFTrajectory` の表示を全部、無効 → 有効に入れ直す（線を消す）。jsk のヘッダは使わない（`rviz_common::Display` のクラス名で探す）。

- [ ] **Step 1: rviz 設定を直す**
- [ ] **Step 2: 再生パネルを直す**。「時刻が戻ったか」の判定は Qt に触れない所（`PlaybackModel`）に置き、gtest を足す（`ClockWentBack`: 0.5 秒以上戻ったら真、0.4 秒では偽、進んだら偽、最初の 1 回は偽）。
- [ ] **Step 3: テストが通ることを確かめる**（`WS_TEST rabbits_gui`）
- [ ] **Step 4: 画面で確かめる**（`ros2 launch rabbits_bringup gamma_replay.launch.py bag:=...` を画面用のコンテナで起動する）
  - 12-03 の bag: 走っている場面で、3D ビューの中でモデルが床の格子の上を動き、後ろに黄色の線が伸びる。Cmd と Act は重なったまま一緒に動く。`SHOT t6-run`。
  - 前進（W）の場面で、軌跡がモデルの後ろに残り、モデルは前（首の向き）へ進む。逆なら、符号（Task 3 の決まり）を見直す。
  - 無限回転の場面で、画面（カメラ）は回らず、モデルがその場で回る。
  - 生きていた区間の中で、先へ 100 秒、戻って 90 秒と飛ぶ。どちらも 1 秒以内に、その時刻の位置にモデルが出て、古い線と直線が残らない。`SHOT t6-seek`。
  - 末尾まで再生して頭に戻ったあと（ループ）も、古い線が残らない。
  - 機体が止まっていた区間へ飛ぶ。モデルは表示から消えず（白いまま、最後の位置に出る）、エラーが出続けない。
  - 12-01 の bag: 焼き込みと再生が通る。復電のジャンプ先 3 つの前後で、向きが跳ばない。
  - `20261205-192222`: 走行の場面（450〜458 秒）で軌跡が出る。グラフ、テキスト、入力パネル、再生パネルは今までどおり。
  - 描く速さ（rviz の fps）が、軌跡を足す前と比べて 2 fps 以上落ちていない。
- [ ] **Step 5: README を直す**: インターフェース（launch の入力に `/tf`）、「画面の見方」に軌跡の行、「運用上の注意」に、位置は車輪の実測と IMU から計算した参考の値であること（滑りは入らない）、止まっていた区間では最後の位置に出ること。スクリーンショットを、軌跡の出ている画面に差し替える。
- [ ] **Step 6: 設計書を合わせる**: 7 節の 3（`base_position` を挟むこと、`odom` パラメータ）、9.3 節（時刻が戻ったときも線を消す）、9.5 節（TF の木、視点の `Target Frame`、軌跡の色と幅）。Ref をやめたこと（理由: 無限回転のたびに、Ref と Cmd の首の向きが通信の遅れのぶんずれて溜まる）を、冒頭と 10 節の表に書く。Ref の節（4 節の選択、7 節の 2、8.5 節、8.6 節）は、やめたことが分かる注記を付けて残す。
- [ ] **Step 7: Commit**（メッセージ: `bag の再生に、床の上の移動と軌跡を足す`）と、3 リポジトリの push（依存の順。CI を 1 つずつ確かめる）
