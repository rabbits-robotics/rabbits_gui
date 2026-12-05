# rosbag の再生ビューア 2 段目（グラフ・テキスト・入力パネル）実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** bag の再生の画面に、モータごとのトルク / 電流のグラフ（jsk_rviz_plugins の Plotter2D）、モード・HP・熱量のテキスト、キーとマウスの入力パネルを足す。

**Architecture:** jsk_rviz_plugins は Dev Container のイメージに apt で入れ（通常の apt に入るのを待つ）、自分たちのパッケージは rviz の設定から実行時に使うだけにする。グラフ用の値とテキストは、届いたメッセージを写すだけの小さなノード 2 つ（`motor_plot_node`、`status_text_node`）が `std_msgs` の型で出す。入力は rviz のパネル（`InputPanel`）が直接描く。判断の部分は `core/` に置いて gtest で検証する。

**Tech Stack:** ROS 2 Jazzy、C++17、ament_cmake、gtest、rviz_common（Panel）、Qt5 Widgets、jsk_rviz_plugins 3.0.2（Plotter2D、String。実行時のみ）、Docker

**Spec:** `rabbits_ws/src/rabbits_gui/docs/superpowers/specs/2026-12-05-bag-replay-viewer-design.md`（この計画は 10 節の 2 段目。温度のグラフのデータは 3 段目で入る）

## Global Constraints

- コミットは **ステージしてユーザーのレビューと明示的な承認を得てから**。各タスクの Commit ステップは「`git add` → 承認待ち → `git commit`」の意味。コミットメッセージは 1 行の日本語、経緯は書かない、Co-Authored-By は付けない。ブランチは `main`。push は別に承認を得る。
- コミットの前に、ステージした差分を検査する。当たったらコミットせずにユーザーに見せる。検査の結果は変数に受けてから判定する（`grep ... | head && ...` のようにパイプの後ろの終了コードで判定しない）:
  `HITS=$(git diff --cached | grep -nE "@(gmail|icloud|yahoo|outlook)|raspberry-pi-|192\.168\.|C:[\\/]+Users|/home/[a-z]|([0-9A-Fa-f]{2}:){5}")`（PC のユーザー名も検査に足す）
- 公開リポジトリなので、コード、コメント、README、コミットメッセージに、メールアドレス、ユーザー名、ホスト名、ローカルの絶対パス、タスク管理の場所や番号を書かない。
- 実装は C++（launch のみ Python）。関数は `PascalCase`、変数は `snake_case`、メンバ変数は末尾 `_`、定数は `UPPER_SNAKE_CASE`、拡張子は `.hpp` / `.cpp`。include は外部 `<>`、自リポジトリ `""`、C++ 標準 → ROS / Qt → 他リポジトリ → 自分の順でグループを空行で分ける。整形は `ament_uncrustify` に合わせる。改行コードは LF。
- 名前空間の別名（`namespace x = a::b;`）を使わない。using 宣言と型の別名（`using X = ...;`）はよい。
- 新しいクラスと関数は `namespace rabbits_gui` に入れる。ファイルは `types/`（データだけ）、`core/`（rclcpp にも Qt にも触れない）、`node/`（rclcpp に触れる）、`panel/`（Qt / rviz に触れる）に分ける。`test/` は平らなまま。
- 自分たちのパッケージを jsk_rviz_plugins にビルド時に依存させない。`CMakeLists.txt` と `.repos` に jsk を書かない。`package.xml` には、通常の apt に入ったあとで `<exec_depend>jsk_rviz_plugins</exec_depend>` だけを足す（Task 5）。jsk の独自メッセージ（`jsk_rviz_plugins/msg/OverlayText`）を使わない。
- ノードとパネルは内部状態を持たない（届いたメッセージを写すだけ）。持つ場合は「直近 N 秒」に限り、時刻が戻ったら捨てる。
- rabbits_gui の README は handbook（`.github/docs/ros2-package.md`）のテンプレートの章立てを守る。画像は「使い方」の章に置く。rabbits_ws の README は `.github/docs/ros2-workspace.md` に従う。
- 既存の `rviz/gamma.rviz`、`launch/gamma_rviz.launch.py`、`imu_footprint_node` は変えない。
- ROS 2 のビルドとテストは、開発コンテナ `ws_dev` で行う。以下を「`WS_TEST <pkg>`」と書く:
  ```bash
  docker exec ws_dev bash -lc \
    "cd ~/rabbits_ws && source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=42 && \
     colcon build --packages-up-to <pkg> && colcon test --packages-select <pkg> && \
     colcon test-result --test-result-base build/<pkg> --verbose"
  ```
  `ws_dev` に jsk は要らない（ビルドにもテストにも使わない）。
- 画面の確認は、Dev Container と同じイメージから起動した使い捨てのコンテナで行う。rabbits_ws を読み取り専用でマウントし、Xvfb、imagemagick、xdotool を入れる。jsk_rviz_plugins は、通常の apt に入るまでは、このコンテナの中だけテスト用の apt（`ros2-testing`）から入れる。撮るコマンドを「`SHOT <名前>`」と書く。撮った PNG を開いて目で確かめる:
  ```bash
  # コンテナの中。先に Xvfb :99 -screen 0 1600x900x24 & を起動しておく
  DISPLAY=:99 import -window root /tmp/<名前>.png
  ```
  rviz の設定のウィンドウ位置は 2 枚目のモニタ用（X = 1920）なので、設定を写して X / Y / Width / Height を仮想画面に合わせたものを `rviz_config:=` で渡す。短時間だけ動かす監視スクリプトは、通信の相手を見つけ切れずに 0 件を返すことがある。監視は先に 1 本立てて 8 秒以上待ってから操作する。
- 手元の bag（git 管理外）: `rabbits_ws/bag/20261203-000057`（再生用 bag は `.replay`）。機体が生きていた区間は始点から 226.4〜391.1 秒。Space は、区間の頭から 25.7〜28.4 秒、44.9〜48.3 秒、91.2〜99.3 秒の間に押されている。左リーンは区間の頭から 90.3〜130.8 秒。
- 関節名と短い名前（この順）: `yaw_joint` → `yaw`、`pitch_joint` → `pitch`、`right_front_wheel_joint` → `wheel_fr`、`left_front_wheel_joint` → `wheel_fl`、`right_back_wheel_joint` → `wheel_br`、`left_back_wheel_joint` → `wheel_bl`、`right_front_leg_joint` → `leg_fr`、`left_front_leg_joint` → `leg_fl`、`right_back_leg_joint` → `leg_br`、`left_back_leg_joint` → `leg_bl`。
- モードの判定（rabbits_interface が出している値）: 無限回転は `chassis` モードが 1、低速は `speed` モードが 0（1 が既定の走り）、しゃがみは `body_height` が 0.0（既定 0.75）、リーンは `body_roll` が −0.15 で左、+0.15 で右。

## Review Focus

1. **jsk_rviz_plugins が入っていない環境で起動する**（古いイメージのコンテナ）: rviz は落ちず、モデルと再生パネルと入力パネルは動く。グラフとテキストだけが出ない。README にそう書いてある（Task 5）。
2. **`joint_states` の関節が途中で増減する**（復電の直後は 8 → 9 → 10 と増える）、**effort の配列が name より短い**: 無い関節の値は出さず、落ちない（Task 2）。
3. **`reference_command` の `mode_name` と `mode_value` の長さが違う、知らないモード名が入っている、`chassis` が無い**: 落ちずに、分かる範囲だけで表示する（Task 3）。
4. **入力や HP が来ない区間**（機体が止まっている、ゲームパッドで操作した bag）: 入力パネルは薄くなり、HP と熱量は `--` になる。古い値を出し続けない（Task 3、Task 4）。
5. **スライダーで時刻が戻る**: マウスの移動量の合計と、HP の「新しさ」の判定が、戻る前の値を引きずらない（Task 3、Task 4）。

---

### Task 1: Dev Container に jsk_rviz_plugins を入れる（rabbits_ws）

**実行の順番: Task 2 → 3 → 4 のあとに行う。** jsk_rviz_plugins 3.0.2 は ROS の配布リスト（rosdistro の Jazzy）に登録済みで、テスト用の apt（`ros2-testing`）にはバイナリがあるが、通常の apt にはまだ無い（2026-12-05 時点）。通常の apt に入るのを待つ（ユーザー決定）。Task 2〜4 は jsk に依存しない。

**Files:**（リポジトリは rabbits_ws）
- Modify: `.devcontainer/Dockerfile`、`README.md`

**Interfaces:**
- Consumes: なし
- Produces: jsk_rviz_plugins が入った Dev Container のイメージ。rviz2 から `jsk_rviz_plugin/Plotter2D` と `jsk_rviz_plugin/String` が使える。

決めたこと:

- 通常の apt に `ros-jazzy-jsk-rviz-plugins` が入っていれば、Dockerfile の apt のパッケージ一覧に 1 行足すだけにする。ソースからはビルドしない。
- **この Task に来た時点で通常の apt にまだ無ければ、進め方をユーザーに相談する**（待つ、ソースからビルドする、のどちらか）。テスト用の apt（`ros2-testing`）は Dockerfile に足さない（ほかの ROS パッケージも未検証の版に上がるため）。
- `default_package_list.repos` と `ci.repos` には足さない。
- README の「開発環境」に、jsk_rviz_plugins がイメージに入っていること、何に使うか（bag の再生ビューアのグラフとテキスト）、イメージを作り直す必要があること（Dev Containers: Rebuild Container）を書く。
- それまでの画面の確認（Task 4、Task 5）は、使い捨てのコンテナの中だけ、テスト用の apt から jsk を入れて行う。リポジトリの Dockerfile には書かない。

- [ ] **Step 1: 通常の apt にあるかを確かめる**

  Run: `docker run --rm ros:jazzy-ros-base bash -c "apt-get update -qq && apt-cache policy ros-jazzy-jsk-rviz-plugins"`
  Expected: `Candidate:` に版が出る。出なければ、ユーザーに相談して止まる。

- [ ] **Step 2: Dockerfile に 1 行足し、イメージをビルドする**

  Run（PowerShell）: `docker build -t rabbits_ws:jsk .devcontainer`
  Expected: 成功する。

- [ ] **Step 3: イメージの中で確かめる**

  Run: `docker run --rm rabbits_ws:jsk bash -ic "ros2 pkg prefix jsk_rviz_plugins"`
  Expected: `/opt/ros/jazzy`。

- [ ] **Step 4: Plotter2D とテキストが描けることを確かめる**（使い捨てのコンテナ、Xvfb。Task 2〜4 の間に、テスト用の apt から入れた jsk で先に確かめておく）

  `std_msgs/Float32` を 1 本と `std_msgs/String`（日本語、2 行）を `ros2 topic pub` で流し、Plotter2D と `jsk_rviz_plugin/String` を 1 つずつ置いた rviz 設定で rviz2 を起動する。`SHOT jsk-check`。
  Expected: グラフに線が出る。テキストが 3D ビューの上に重ねて出て、日本語の 2 行が読める。
  **テキストが重ね書きにならない、2 行にならない、日本語が出ないときは**、Task 5 のテキストの表示を `rviz_2d_overlay_plugins`（apt の `ros-jazzy-rviz-2d-overlay-plugins`。`std_msgs/String` を `OverlayText` に変える付属のノードを使う）に替える。その場合は Dockerfile にもう 1 行足す。どちらにしたかを台帳に書く。

- [ ] **Step 5: README を直す**
- [ ] **Step 6: Commit**（rabbits_ws: `Dev Container に jsk_rviz_plugins を入れる`）

---

### Task 2: モータごとのグラフの値 `EffortPlotValues` と `motor_plot_node`

**Files:**（ここからリポジトリは rabbits_gui）
- Create: `include/rabbits_gui/types/view_types.hpp`、`include/rabbits_gui/core/motor_plot.hpp`、`src/core/motor_plot.cpp`、`include/rabbits_gui/node/motor_plot_node.hpp`、`src/node/motor_plot_node.cpp`
- Modify: `CMakeLists.txt`、`package.xml`（`<depend>std_msgs</depend>`）、`config/gamma.yaml`
- Test: `test/test_motor_plot.cpp`、`test/test_motor_plot_node.cpp`

**Interfaces:**
- Consumes: なし
- Produces:
  ```cpp
  namespace rabbits_gui
  {
  // types/view_types.hpp
  struct PlotJoint
  {
    std::string joint;       // URDF の関節名
    std::string short_name;  // トピック名に使う短い名前
  };
  struct PlotValue
  {
    std::string short_name;
    float value;
  };

  // core/motor_plot.hpp
  // joints に載っている関節のうち、names にあって efforts に値があるものだけ、effort の絶対値を返す（joints の順）
  std::vector<PlotValue> EffortPlotValues(
    const std::vector<PlotJoint> & joints, const std::vector<std::string> & names,
    const std::vector<double> & efforts);
  }  // namespace rabbits_gui
  ```
  ノード `motor_plot_node`（クラス `rabbits_gui::MotorPlotNode`、実行ファイル `motor_plot_node`）:

  | 向き | トピック | 型 | 内容 |
  |---|---|---|---|
  | 入力 | `motor_joint_states` | `sensor_msgs/JointState` | モータのフィードバック |
  | 出力 | `plot/<短い名前>/effort` | `std_msgs/Float32` | effort の絶対値（Yaw は [A]、ほかは [Nm]）。入力を受けるたびに出す |

  | パラメータ | 既定 | 内容 |
  |---|---|---|
  | `joints` | （必須） | 関節名の並び |
  | `short_names` | （必須） | 短い名前の並び。`joints` と同じ長さ |

決めたこと:

- 絶対値にするのは、Plotter2D の色が負の値で変わらないため（設計書 3 節）。
- 出力のトピックは、起動時にパラメータの関節ぶんを全部作る。値が無い関節は、そのメッセージでは出さない。
- `joints` と `short_names` の長さが違う、空、短い名前が重なるときは、`std::invalid_argument` で起動しない。
- 温度（`plot/<短い名前>/temperature`）は 3 段目で足す。ここでは出さない。
- ライブラリ: `core/motor_plot.cpp` は `rabbits_gui_core` に足す。ノードは、既存の `imu_footprint_node` と同じ形（main を `RABBITS_GUI_EXCLUDE_MAIN` で外したテスト用ライブラリ）にする。

- [ ] **Step 1: 失敗するテストを書く**

  `test/test_motor_plot.cpp`（`joints` は Global Constraints の 10 個）:

  | テスト名 | 入力 | 期待 |
  |---|---|---|
  | `PicksByNameNotByIndex` | names を逆順にした 10 関節、efforts はそれに対応 | 返る順は `joints` の順。値は名前どおり |
  | `NegativeEffortBecomesPositive` | `yaw_joint` の effort −7.9 | `yaw` が 7.9 |
  | `MissingJointIsSkipped` | names に `left_back_leg_joint` が無い（9 関節） | 9 個返る。`leg_bl` が無い |
  | `ShortEffortArrayIsSkipped` | names 10 個、efforts 8 個 | 先頭 8 個の名前に当たる関節だけ返る |
  | `UnknownJointIsIgnored` | names に `roll_joint` が混ざる | `roll` は返らない |
  | `EmptyMessageGivesNothing` | names も efforts も空 | 空 |

  `test/test_motor_plot_node.cpp`（rclcpp を使う）:

  | テスト名 | 内容 | 期待 |
  |---|---|---|
  | `PublishesAbsoluteEffortPerJoint` | 2 関節（`yaw_joint` → `yaw`、`left_back_leg_joint` → `leg_bl`）で起動し、effort が −7.9 と 0.91 の `JointState` を送る | `plot/yaw/effort` に 7.9、`plot/leg_bl/effort` に 0.91 が届く |
  | `MismatchedParameterLengthsThrow` | `joints` 2 個、`short_names` 1 個 | `std::invalid_argument` |
  | `DuplicateShortNamesThrow` | 短い名前が同じ | `std::invalid_argument` |

- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`、ヘッダが無くてコンパイル失敗）
- [ ] **Step 3: 実装する**。`config/gamma.yaml` に `motor_plot_node` の `joints` と `short_names`（10 個）を足す
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`。`test_motor_plot_node` は単体で 3 回続けて通ること）
- [ ] **Step 5: Commit**（`グラフ用にモータごとの effort を出す motor_plot_node を追加する`）

---

### Task 3: モード・HP・熱量のテキスト `StatusText` と `status_text_node`

**Files:**
- Create: `include/rabbits_gui/core/status_text.hpp`、`src/core/status_text.cpp`、`include/rabbits_gui/node/status_text_node.hpp`、`src/node/status_text_node.cpp`
- Modify: `include/rabbits_gui/types/view_types.hpp`、`CMakeLists.txt`、`package.xml`（`<depend>rabbits_msgs</depend>`）、`.repos`（rabbits_msgs を足す）、`config/gamma.yaml`
- Test: `test/test_status_text.cpp`、`test/test_status_text_node.cpp`

**Interfaces:**
- Consumes: なし
- Produces:
  ```cpp
  namespace rabbits_gui
  {
  // types/view_types.hpp
  struct StatusRules
  {
    std::string chassis_mode = "chassis";
    uint8_t spin_value = 1;         // chassis モードがこの値なら無限回転
    std::string speed_mode = "speed";
    uint8_t slow_value = 0;         // speed モードがこの値なら低速
    float crouch_height = 0.3f;     // body_height がこれ未満ならしゃがみ
    float lean_roll = 0.05f;        // |body_roll| がこれを超えたらリーン（負 = 左、正 = 右）
  };
  struct ReferenceView
  {
    bool valid = false;             // 新しい reference_command を受けている
    std::vector<std::string> mode_name;
    std::vector<uint8_t> mode_value;
    float body_height = 0.0f;
    float body_roll = 0.0f;
  };
  struct RobotView
  {
    bool valid = false;             // 新しい game_data_robot を受けている
    uint16_t hp = 0;
    uint16_t max_hp = 0;
    uint16_t heat = 0;
    uint16_t max_heat = 0;
  };

  // core/status_text.hpp
  // 2 行の文字列を返す（1 行目はモード、2 行目は HP と熱量。行の区切りは "\n"）
  std::string StatusText(
    const ReferenceView & reference, const RobotView & robot, const StatusRules & rules);
  // 最後に受けた時刻から、値がまだ新しいか。時刻が戻っていたら（now < last）古いとみなす
  bool IsFresh(int64_t last_ns, int64_t now_ns, int64_t timeout_ns);
  }  // namespace rabbits_gui
  ```
  ノード `status_text_node`（クラス `rabbits_gui::StatusTextNode`）:

  | 向き | トピック | 型 | 内容 |
  |---|---|---|---|
  | 入力 | `reference_command` | `rabbits_msgs/ReferenceCommand` | 機体への指令 |
  | 入力 | `game_data_robot` | `rabbits_msgs/GameDataRobot` | HP と熱量 |
  | 出力 | `status_text` | `std_msgs/String` | 2 行のテキスト。10 Hz |

  | パラメータ | 既定 | 内容 |
  |---|---|---|
  | `chassis_mode` / `spin_value` / `speed_mode` / `slow_value` / `crouch_height` / `lean_roll` | `StatusRules` の既定 | 判定の決まり |
  | `timeout` | `1.0` | [s] これ以上届かなければ `--` にする |

決めたこと（文字列は、この通りに出す）:

- 1 行目: `モード: ` に、当てはまるものを ` / ` でつなぐ。順番は `無限回転`、`しゃがみ`、`リーン 左` または `リーン 右`、`低速`。1 つも当てはまらなければ `通常`。`reference.valid` が false なら `モード: --`。
- 2 行目: `HP 180 / 200   熱量 40 / 90`（区切りは半角スペース 3 つ）。`robot.valid` が false なら `HP -- / --   熱量 -- / --`。
- モードは名前で引く。`mode_name` に無いモードは「当てはまらない」として扱う。`mode_value` が `mode_name` より短いときは、値がある分だけを見る。
- 新しさの判定はノードの時計（再生では sim time）で行う。メッセージを受けた時刻を覚えておき、タイマーのたびに `IsFresh` で `valid` を決める。

- [ ] **Step 1: 失敗するテストを書く**

  `test/test_status_text.cpp`（モードは `{"load", "fire", "speed", "chassis", "stabilize"}`、既定は `{0, 0, 1, 0, 1}`、`body_height` 0.75、`body_roll` 0、HP 180 / 200、熱量 40 / 90）:

  | テスト名 | 変える所 | 期待（1 行目 / 2 行目） |
  |---|---|---|
  | `NormalDriving` | なし | `モード: 通常` / `HP 180 / 200   熱量 40 / 90` |
  | `Spin` | `chassis` = 1 | `モード: 無限回転` |
  | `CrouchAndSlow` | `body_height` = 0.0、`speed` = 0 | `モード: しゃがみ / 低速` |
  | `SpinWithLeanLeft` | `chassis` = 1、`body_roll` = −0.15 | `モード: 無限回転 / リーン 左` |
  | `LeanRight` | `body_roll` = +0.15 | `モード: リーン 右` |
  | `SmallRollIsNotLean` | `body_roll` = 0.04 | `モード: 通常` |
  | `NoReferenceShowsDashes` | `reference.valid` = false | `モード: --` |
  | `NoRobotShowsDashes` | `robot.valid` = false | 2 行目が `HP -- / --   熱量 -- / --` |
  | `MissingChassisModeIsNotSpin` | `mode_name` から `chassis` を外す | `モード: 通常`（落ちない） |
  | `ShortModeValueArray` | `mode_value` を 2 個にする（`speed` と `chassis` の値が無い） | `モード: 通常`（落ちない。値の無いモードは当てはまらない） |
  | `UnknownModeNameIsIgnored` | `mode_name` に `turbo` = 1 を足す | `モード: 通常` |
  | `FreshWithinTimeout` | `IsFresh(S(10), S(10.9), S(1))` / `IsFresh(S(10), S(11.1), S(1))` | true / false |
  | `TimeWentBackwardIsStale` | `IsFresh(S(10), S(9), S(1))` | false |

  `test/test_status_text_node.cpp`:

  | テスト名 | 内容 | 期待 |
  |---|---|---|
  | `PublishesTwoLines` | `reference_command`（`chassis` = 1）と `game_data_robot`（HP 180 / 200、熱量 40 / 90）を送る | `status_text` に `モード: 無限回転\nHP 180 / 200   熱量 40 / 90` が届く |
  | `DashesBeforeAnyMessage` | 何も送らない | `モード: --\nHP -- / --   熱量 -- / --` が届く |

- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
- [ ] **Step 3: 実装する**。`config/gamma.yaml` に `status_text_node` のパラメータを足す
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`。ノードのテストは単体で 3 回）
- [ ] **Step 5: Commit**（`モードと HP のテキストを出す status_text_node を追加する`）

---

### Task 4: 入力パネル `InputPanel`

**Files:**
- Create: `include/rabbits_gui/core/input_history.hpp`、`src/core/input_history.cpp`、`include/rabbits_gui/panel/input_panel.hpp`、`src/panel/input_panel.cpp`、`include/rabbits_gui/panel/dock_placement.hpp`、`src/panel/dock_placement.cpp`
- Modify: `src/panel/playback_panel.cpp`、`include/rabbits_gui/panel/playback_panel.hpp`（下へ移す処理を `dock_placement` に出して使う）、`plugins_description.xml`、`CMakeLists.txt`
- Test: `test/test_input_history.cpp`

**Interfaces:**
- Consumes: `rabbits_msgs/msg/GameDataInput`（Task 3 で足す rabbits_msgs への依存を使う）
- Produces:
  ```cpp
  namespace rabbits_gui
  {
  // core/input_history.hpp
  // マウスの移動量を、直近 WINDOW_NS ぶんだけためる。時刻が戻ったら、ためた分を捨てる
  class InputHistory
  {
  public:
    static constexpr int64_t WINDOW_NS = 100'000'000;  // 矢印に出す移動量をためる長さ
    static constexpr int64_t STALE_NS = 500'000'000;   // これ以上届かなければ「入力なし」

    void Add(int64_t t_ns, int dx, int dy);
    // now から WINDOW_NS 以内の合計。now が最後の Add より前（時刻が戻った）なら 0
    void Sum(int64_t now_ns, int & dx, int & dy) const;
    // 1 度も届いていない、STALE_NS 以上届いていない、時刻が戻っている、のどれかなら true
    bool Stale(int64_t now_ns) const;
  };

  // panel/dock_placement.hpp
  // パネルが載っているドックを、ウィンドウの下の領域へ移す。ドックやウィンドウが見つからなければ何もしない
  void PlaceDockAtBottom(QWidget * panel);
  }  // namespace rabbits_gui
  ```
  rviz のパネル。プラグイン名 `rabbits_gui/InputPanel`、クラス `rabbits_gui::InputPanel`。ライブラリは既存の `rabbits_gui_panels`。rviz2 のノードで `game_data_input` を購読する。

決めたこと:

- 描くもの: メッセージにある全キー 27 個（`1`〜`5`、`Tab` `Q` `W` `E` `R` `T`、`A` `S` `D` `F` `G` `H`、`Shift` `Z` `X` `C` `V` `B`、`Ctrl` `Alt` `Space` `Enter`）をキーボードの並びで、マウスの 5 ボタン（左、右、ホイール、サイド 1、サイド 2）と移動量の矢印をその右に。押しているものを塗る。
- マウスの移動量は、`InputHistory::Sum` の合計を矢印にする。向きは、メッセージの値のまま右が +x、**下が −y**（画面では、y が負なら下向きに描く）。
- `InputHistory::Stale` が true の間は、全体を薄く描く。
- 時刻は rviz2 のノードの時計から取る（メッセージに時刻が無い）。
- 100 ms ごとに描き直す。
- 設定に配置の記録が無い初回だけ、`PlaceDockAtBottom` で下へ移す（`PlaybackPanel` と同じ `Placed` の仕組み）。rviz の設定では `InputPanel` を `PlaybackPanel` より先に書き、下の領域で左に入力、右に再生が並ぶようにする。入力パネルの幅は中身に合わせて固定し、残りを再生パネルが使う。
- `PlaybackPanel` の下へ移す処理は `PlaceDockAtBottom` に置き換える。動きは変えない。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_input_history.cpp`）

| テスト名 | 内容 | 期待 |
|---|---|---|
| `SumsWithinWindow` | `Add(S(10.00), 3, -1)`、`Add(S(10.05), 2, -2)` のあと `Sum(S(10.08))` | (5, −3) |
| `DropsOlderThanWindow` | 上のあと `Sum(S(10.12))` | (2, −2)（10.00 の分は 0.1 秒より古い） |
| `EmptyAfterWindow` | 上のあと `Sum(S(10.30))` | (0, 0) |
| `TimeWentBackwardClears` | `Add(S(10), 5, 5)` のあと `Add(S(3), 1, 1)`、`Sum(S(3.01))` | (1, 1)（10 秒の分を引きずらない） |
| `SumBeforeLastAddIsZero` | `Add(S(10), 5, 5)` のあと `Sum(S(9))` | (0, 0) |
| `StaleBeforeAnyInput` | 何も入れずに `Stale(S(1))` | true |
| `FreshThenStale` | `Add(S(10), 0, 0)` のあと `Stale(S(10.4))` / `Stale(S(10.6))` | false / true |
| `StaleWhenTimeWentBackward` | `Add(S(10), 0, 0)` のあと `Stale(S(5))` | true |
| `DoesNotGrowWithoutBound` | 0.001 秒おきに 100,000 回 `Add` | ためている数が 0.1 秒ぶん（約 100 個）を大きく超えない（テスト用に `size()` を持つ） |

- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
- [ ] **Step 3: `InputHistory` を実装し、テストを通す**
- [ ] **Step 4: `PlaceDockAtBottom` に出し、`PlaybackPanel` をそれに替える**。`InputPanel` を実装し、`plugins_description.xml` に足す
- [ ] **Step 5: ビルドとリンターが通ることを確かめる**（`WS_TEST rabbits_gui`）
- [ ] **Step 6: 画面で確かめる**（jsk を入れた使い捨てコンテナ、Xvfb。rviz の設定は、`gamma_replay.rviz` を写して `InputPanel` を `PlaybackPanel` の前に足したものを一時的に使う）

  1. 起動直後 `SHOT input-start`: 下の領域に、左に入力パネル、右に再生パネルが並ぶ。再生パネルは今までどおり使える。入力パネルは薄い（まだ入力が届いていない）。
  2. 機体が生きていた区間の頭 + 46 秒へ飛んで `SHOT input-space`: `Space` が塗られている。パネルは薄くない。
  3. 再生したまま 5 秒おきに 3 枚撮る: 押されたキーが変わっている。マウスを動かしている場面で矢印が出ている。
  4. 一時停止して 1 秒後に `SHOT input-paused`: 薄くならず、止めた時点のキーと矢印が出たまま（時刻は bag の時刻で見るので、止めている間は古くならない）。

- [ ] **Step 7: Commit**（`入力パネル InputPanel を追加する`）

---

### Task 5: rviz 設定（グラフ 20 枚、テキスト、入力パネル）、launch、README、通しの確認

**Files:**
- Modify: `rviz/gamma_replay.rviz`、`launch/gamma_replay_view.launch.py`、`README.md`、`package.xml`（説明と、`<exec_depend>jsk_rviz_plugins</exec_depend>`）
- 確認だけ（リポジトリは rabbits_bringup）: `gamma_replay.launch.py` は変えない

**Interfaces:**
- Consumes: Task 1 のイメージ、Task 2〜4 のノードとパネル
- Produces: `ros2 launch rabbits_bringup gamma_replay.launch.py bag:=<bag>` で、グラフ、テキスト、入力パネルつきの画面が出る

決めたこと:

- `gamma_replay_view.launch.py` に、`motor_plot_node`（`motor_joint_states` → `/motor_joint_states`）と `status_text_node`（`reference_command` → `/reference_command`、`game_data_robot` → `/game_data_robot`）を足す。パラメータは `config/gamma.yaml`。トピックは絶対名 `/plot/<短い名前>/effort` と `/status_text` で出るようにする。
- `gamma_replay.rviz`:
  - パネルの一覧に `rabbits_gui/InputPanel` を、`PlaybackPanel` の前に足す。
  - テキスト: `jsk_rviz_plugin/String`、トピック `/status_text`。3D ビューの上端、グラフの右（`left` 240、`top` 10）。文字は 14 pt、背景は黒の半透明。（Task 1 の Step 4 で替えたときは、そちらの表示）
  - Plotter2D を 20 枚。3D ビューの左端に縦 10 行 × 横 2 列。左の列がトルク / 電流（`/plot/<短い名前>/effort`）、右の列が温度（`/plot/<短い名前>/temperature`。3 段目までは何も出ない）。行の順は Global Constraints の関節の順。
  - 1 枚は幅 104、高さ 52。左の列は `left` 8、右の列は `left` 120。`top` は 10 から 76 ずつ。
  - 共通の設定: `auto scale` 切、`min value` 0、`auto color change` 入、`max color` 赤（255; 40; 40）、線の色 25; 255; 240、`Buffer length` 500（100 Hz で 5 秒）、`show caption` 入、`text size` 8、背景は黒の 0.45、`update interval` 0.04。
  - `max value`: Yaw 8.0、Pitch 1.0、車輪 1.35、脚 4.0、温度 80。
  - 表示の名前（見出しに出る）: `Yaw [A]`、`Pitch [Nm]`、`Wheel FR` … `Leg BL`、温度は `Yaw [C]` …。
- README: 「構成」「インターフェース」「使い方」に 2 つのノードと入力パネルを足す。「運用上の注意」に、グラフとテキストは jsk_rviz_plugins が要ること（Dev Container のイメージに入っている。無い環境では rviz は動くが、グラフとテキストだけ出ない）、温度のグラフは 3 段目まで空であること、右後の車輪の温度は 194 ℃ 固定の個体であることを足す。「使い方」のスクリーンショットを、グラフと入力パネルの入ったものに差し替える。

- [ ] **Step 1: launch と rviz 設定を直す**
- [ ] **Step 2: ビルドとリンターが通ることを確かめる**（`WS_TEST rabbits_gui`、`WS_TEST rabbits_bringup`）
- [ ] **Step 3: 通しで確かめる**（jsk を入れた使い捨てコンテナ、Xvfb。`ros2 launch rabbits_bringup gamma_replay.launch.py bag:=<12-03 の bag>`）

  1. `SHOT stage2-start`: グラフ 20 枚の枠、テキスト（`モード: --` または `通常`、HP は `--`）、入力パネル、再生パネルが出ている。
  2. 機体が生きていた区間の頭 + 45 秒へ飛んで再生、2 秒後に `SHOT stage2-space`: テキストが `モード: 無限回転`、HP が数字、入力パネルの `Space` が塗られ、左の列のグラフ 10 枚に線が流れている。右の列（温度）は空。
  3. 区間の頭 + 110 秒（左リーン中）: テキストが `モード: リーン 左`。
  4. 巻き戻し（+110 → +20）: グラフとテキストと入力が、飛んだ先の内容に 1 秒以内に変わる。
  5. `ros2 topic hz /plot/yaw/effort` が約 100 Hz、`/status_text` が約 10 Hz。
  6. rviz の右下の fps が 15 以上。
  7. Yaw の電流が上限に近い場面（区間の頭の直後の復電キック、または首を振っている場面）で、`Yaw [A]` の線の色が赤に寄る。
- [ ] **Step 4: jsk の無い環境で確かめる**（`ws_gui` などの古いイメージ、または jsk を読み込まないシェル）

  Expected: rviz2 は落ちない。モデル、再生パネル、入力パネルは動く。グラフとテキストの表示はエラーの印が付くだけ。

- [ ] **Step 5: README を直し、スクリーンショットを差し替える**
- [ ] **Step 6: ユーザーに実物を見てもらう**

  画面を出すコンテナは、新しいイメージ（jsk 入り）で作り直す必要がある。既存の `ws_gui` を作り直してよいかをユーザーに確認してから行う。

- [ ] **Step 7: Commit**（rabbits_gui: `再生の画面にグラフとテキストと入力パネルを足す`）
