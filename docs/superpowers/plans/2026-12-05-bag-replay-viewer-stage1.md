# rosbag の再生ビューア 1 段目（焼き込み・再生の launch・再生パネル）実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 元の bag のフォルダを 1 つ渡すと、時計の飛びを除いた再生用 bag と索引を作り、rviz で Cmd / Act の 2 体を、再生パネルのスライダーで前後に行き来して見られるようにする。

**Architecture:** 焼き込み（`replay_bake`）が元の bag を 2 回読み、最後の時計の飛びより後だけを再生用 bag に写して、索引（`replay_index.yaml`）を書く。再生は `ros2 bag play --loop --clock` に任せ、rviz のパネル（`PlaybackPanel`）が rosbag2 のサービスで操作する。パネルの判断（時刻 ↔ スライダー、復電へのジャンプ、終点の手前での自動停止）と、サービスの呼び出しは、Qt に触れないクラスに分けて gtest で検証する。全ノードを sim time で動かす。

**Tech Stack:** ROS 2 Jazzy、C++17、ament_cmake、gtest、rosbag2_cpp（mcap）、rosbag2_interfaces、rviz_common（Panel）、Qt5 Widgets、pluginlib、yaml-cpp

**Spec:** `rabbits_ws/src/rabbits_gui/docs/superpowers/specs/2026-12-05-bag-replay-viewer-design.md`（この計画は 10 節の 1 段目。2 段目以降は別の計画にする）

## Global Constraints

- コミットは **ステージしてユーザーのレビューと明示的な承認を得てから**。各タスクの Commit ステップは「`git add` → 承認待ち → `git commit`」の意味。コミットメッセージは 1 行の日本語、経緯は書かない、Co-Authored-By は付けない。ブランチは `main`。
- コミットの前に、ステージした差分を検査する。当たったらコミットせずにユーザーに見せる:
  `git diff --cached | grep -nE "@(gmail|icloud|yahoo|outlook)|raspberry-pi-|192\.168\.|C:[\\/]+Users|/home/[a-z]|([0-9A-Fa-f]{2}:){5}"`（PC のユーザー名も検査に足す）
- 公開リポジトリなので、コード、コメント、README、コミットメッセージに、メールアドレス、ユーザー名、ホスト名、ローカルの絶対パス、タスク管理の場所や番号を書かない。
- 実装は C++（launch のみ Python）。関数は `PascalCase`、変数は `snake_case`、メンバ変数は末尾 `_`、定数は `UPPER_SNAKE_CASE`、拡張子は `.hpp` / `.cpp`。include は外部 `<>`、自リポジトリ `""`、C++ 標準 → ROS / Qt → 他リポジトリ → 自分の順でグループを空行で分ける。整形は `ament_uncrustify` に合わせる（関数とクラスの `{` は次の行、`Type & name`、インデント 2）。改行コードは LF。
- 新しいクラスと関数は `namespace rabbits_gui` に入れる（既存の `ImuFootprintNode` は変えない）。
- ファイルは、何に依存するかで 4 つのフォルダに分ける。`include/rabbits_gui/` と `src/` の両方を同じ分け方にし、`test/` は平らなままにする。
  - `types/`: データだけの構造体と enum（処理を持たない）。再生まわりは `types/replay_types.hpp` の 1 ファイルにまとめる
  - `core/`: rclcpp にも Qt にも触れないロジック。ライブラリ `rabbits_gui_core`
  - `node/`: rclcpp に触れるもの（ノード、実行ファイルの main、サービスのクライアント）
  - `panel/`: Qt / rviz に触れるもの。ライブラリ `rabbits_gui_panels`
- 元の bag は読むだけ。書き込みも削除もしない。
- 自分たちのパッケージを jsk_rviz_plugins に依存させない（1 段目では jsk を使わない）。
- 既存の `rviz/gamma.rviz`、`launch/gamma_rviz.launch.py` は変えない。`imu_footprint_node` は置き場所（`node/`）と include のパスだけを変え、動きは変えない。
- README は handbook（`.github/docs/ros2-package.md`）のテンプレートの章立てを守る。テンプレートに無い章を足さない。使用機体や機体管理リポジトリへのリンクを書かない。
- ROS 2 のビルドとテストは、rabbits_ws を読み書きでマウントした開発コンテナ `ws_dev` で行う。以下を「`WS_TEST <pkg>`」と書く:
  ```bash
  docker exec ws_dev bash -lc \
    "cd ~/rabbits_ws && source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=42 && \
     colcon build --packages-up-to <pkg> && colcon test --packages-select <pkg> && colcon test-result --verbose"
  ```
  `ws_dev` に足りない依存があれば `rosdep install --from-paths src/rabbits_gui --ignore-src -y` で入れる。
- 画面の確認は、同じイメージで GUI の口を持つコンテナ（rabbits_ws を読み取り専用でマウント、Xvfb と imagemagick 入り）で行う。以下を「`SHOT <名前>`」と書く。撮った PNG を開いて目で確かめる:
  ```bash
  # コンテナの中。先に Xvfb :99 -screen 0 1600x900x24 & を起動しておく
  DISPLAY=:99 import -window root /tmp/<名前>.png
  ```
- 手元の bag（git 管理外）: `rabbits_ws/bag/20261203-000057`、`rabbits_ws/bag/20261201-001923`。
- 実測済みの値（設計書 3 節）: 2026-12-03 の bag は、最後の時計の飛びより後が 717.09 秒、`joint_states` が続く区間が 1 つで 164.8 秒、`firmware_reboot` が 1 回。2026-12-01 の bag は、区間が 3 つ（10.2 秒、591.8 秒、36.0 秒）、`firmware_reboot` が 3 回。`firmware_reboot` は、4 回とも区間の始点の 0.98 秒後。

## Review Focus

設計書が直接は書いていないが、使う人が踏みそうな入力。各行のテストは、持ち主のタスクに入れてある。

1. **機体の電源を一度も入れなかった bag**（`joint_states` が 1 つも無い）: 焼き込みは成功し、索引の `alive` と `reboot_jumps` が空になる。パネルは動き、復電のボタンだけ無効になる（Task 1、Task 3、Task 4）。
2. **焼き込みを途中で止めたあとのやり直し**（出力フォルダに mcap はあるが索引が無い）: 次の実行で作り直す（Task 3）。
3. **出力先に関係ないファイルがある**（ユーザーが `.replay` フォルダにメモを置いた、出力先を間違えた）: 何も消さずにエラーで止まる（Task 3）。
4. **プレーヤーがいない・途中で落ちた**: パネルのボタンが無効になり、押しても落ちない。プレーヤーが戻れば有効に戻る（Task 5、Task 6）。
5. **索引が無い・壊れている・長さが 0**: パネルは「索引なし」の表示で無効になる。0 割りをしない（Task 2、Task 4、Task 6）。

---

### Task 1: `BagScanner`（時計の飛び、生きていた区間、復電のジャンプ先）とビルドの土台

**Files:**
- Create: `include/rabbits_gui/types/replay_types.hpp`（`Span` / `MessageKind` / `ScanConfig` / `ScanResult`）、`include/rabbits_gui/core/bag_scanner.hpp`、`src/core/bag_scanner.cpp`
- Move: `include/rabbits_gui/imu_footprint_node.hpp` → `include/rabbits_gui/node/`、`src/imu_footprint_node.cpp` → `src/node/`（include のパスと CMake を合わせる。別のコミットにする）
- Modify: `CMakeLists.txt`、`package.xml`
- Test: `test/test_bag_scanner.cpp`

**Interfaces:**
- Consumes: なし
- Produces:
  ```cpp
  namespace rabbits_gui
  {
  struct Span
  {
    int64_t start_ns;
    int64_t end_ns;
  };
  enum class MessageKind { ALIVE, REBOOT, OTHER };
  struct ScanConfig
  {
    int64_t clock_jump_ns = 60'000'000'000;    // これを超える間隔は時計の飛び
    int64_t alive_gap_ns = 500'000'000;        // ALIVE の間隔がこれ以内なら同じ区間
    int64_t reboot_attach_ns = 3'000'000'000;  // 区間の始点からこれ以内の REBOOT は始点に付ける
  };
  struct ScanResult
  {
    bool empty = true;                  // Add が 1 回も呼ばれていない
    int64_t first_ns = 0;               // 最初のメッセージ（飛びより前を含む）
    int64_t start_ns = 0;               // 残す範囲の始点 = 最後の飛びの直後のメッセージ
    int64_t end_ns = 0;                 // 最後のメッセージ
    std::vector<Span> alive;            // start_ns 以降の、ALIVE が続いた区間
    std::vector<int64_t> reboot_jumps;  // 復電のジャンプ先。昇順、重複なし
  };
  class BagScanner
  {
  public:
    explicit BagScanner(const ScanConfig & config = ScanConfig());
    void Add(int64_t t_ns, MessageKind kind);  // 時刻の昇順で呼ぶ
    ScanResult Finish() const;
  };
  }  // namespace rabbits_gui
  ```
  CMake のライブラリ `rabbits_gui_core`（STATIC、`POSITION_INDEPENDENT_CODE ON`）。Task 2〜4 がここにソースを足す。

決めたこと:

- 飛びは、種類を問わず隣り合う 2 つの `Add` の間隔で見る。飛びを見つけたら、それまでの `alive` と REBOOT を捨て、`start_ns` をその時刻にする。
- REBOOT のジャンプ先: その時刻を含む区間があり、`時刻 − 区間の始点 <= reboot_attach_ns` なら区間の始点。それ以外（区間の途中、どの区間にも入らない）はその時刻。
- ALIVE が 1 つだけの区間は `start_ns == end_ns` の区間として残す。

- [ ] **Step 1: 失敗するテストを書く**（`test/test_bag_scanner.cpp`。時刻は秒で書いて `S(x) = x * 1'000'000'000` で渡す）

| テスト名 | 入力 | 期待 |
|---|---|---|
| `EmptyWhenNothingAdded` | なし | `empty == true` |
| `NoJumpKeepsEverything` | OTHER を 0、1、2 秒 | `empty == false`、`first_ns == S(0)`、`start_ns == S(0)`、`end_ns == S(2)` |
| `DropsBeforeTheLastJump` | OTHER を 0、10、100（飛び）、101、300（飛び）、301 秒 | `first_ns == S(0)`、`start_ns == S(300)`、`end_ns == S(301)` |
| `GapOfExactlyThresholdIsNotAJump` | OTHER を 0、60 秒 | `start_ns == S(0)` |
| `AliveSpanSplitsOnGap` | ALIVE を 10.0、10.1、10.2、11.0、11.1 秒（OTHER を 0.1 秒おきに 10〜12 秒） | `alive` が 2 つ: `{S(10.0), S(10.2)}`、`{S(11.0), S(11.1)}` |
| `ShortAliveGapJoins` | ALIVE を 10.0、10.4、10.8 秒 | `alive` が 1 つ: `{S(10.0), S(10.8)}` |
| `AliveBeforeJumpIsDropped` | ALIVE を 1、1.1 秒、OTHER を 100 秒、ALIVE を 101、101.1 秒 | `alive` が 1 つ: `{S(101), S(101.1)}` |
| `RebootAtSpanHeadJumpsToSpanStart` | ALIVE を 10.00〜12.00 秒に 0.01 秒おき、REBOOT を 10.98 秒 | `reboot_jumps == {S(10.00)}` |
| `RebootInMidSpanJumpsToItself` | 上と同じ ALIVE を 10〜20 秒、REBOOT を 15 秒 | `reboot_jumps == {S(15)}` |
| `RebootOutsideAnySpanJumpsToItself` | OTHER を 0〜5 秒、REBOOT を 3 秒、ALIVE なし | `alive` が空、`reboot_jumps == {S(3)}` |
| `TwoRebootsAtOneHeadGiveOneJump` | ALIVE を 10〜12 秒、REBOOT を 10.5、10.98 秒 | `reboot_jumps == {S(10)}` |
| `ThreeSpansThreeJumps` | ALIVE の区間 3 つ（0〜10.2、64.4〜656.2、661.3〜697.3 秒）、REBOOT を各始点 + 0.98 秒 | `alive.size() == 3`、`reboot_jumps` が 3 つで各区間の始点 |

- [ ] **Step 2: ビルドの土台を足す**

  `package.xml` に `<depend>rosbag2_cpp</depend>`、`<depend>rosbag2_storage</depend>`、`<depend>rosbag2_interfaces</depend>`、`<depend>yaml-cpp</depend>`、`<exec_depend>rosbag2_storage_mcap</exec_depend>`、`<exec_depend>ros2bag</exec_depend>` を足す。
  `CMakeLists.txt` に、`rabbits_gui_core`（いまは `src/core/bag_scanner.cpp` だけ）と `ament_add_gtest(test_bag_scanner ...)` を足す。

- [ ] **Step 3: テストが失敗することを確かめる**

  Run: `WS_TEST rabbits_gui`
  Expected: `bag_scanner.hpp` が無い、または未定義でビルドが失敗する。

- [ ] **Step 4: `BagScanner` を実装する**

- [ ] **Step 5: テストが通ることを確かめる**

  Run: `WS_TEST rabbits_gui`
  Expected: `test_bag_scanner` の 12 件と既存の `test_imu_footprint_node`、リンターが全部通る。

- [ ] **Step 6: Commit**（`BagScanner を追加する`）

---

### Task 2: `ReplayIndex`（索引の読み書き）

**Files:**
- Create: `include/rabbits_gui/core/replay_index.hpp`（`SaveReplayIndex` / `LoadReplayIndex` / `REPLAY_INDEX_FILE`）、`src/core/replay_index.cpp`
- Modify: `include/rabbits_gui/types/replay_types.hpp`（`ReplayIndex` を足す）
- Modify: `CMakeLists.txt`
- Test: `test/test_replay_index.cpp`

**Interfaces:**
- Consumes: `Span`（Task 1）
- Produces:
  ```cpp
  namespace rabbits_gui
  {
  constexpr const char * REPLAY_INDEX_FILE = "replay_index.yaml";
  struct ReplayIndex
  {
    static constexpr int BAKE_VERSION = 1;
    int bake_version = BAKE_VERSION;
    std::string source_bag;   // 元の bag のフォルダ名だけ（パスは入れない）
    int64_t start_ns = 0;
    int64_t end_ns = 0;
    int64_t dropped_ns = 0;   // 元の bag の先頭から切り落とした長さ
    std::vector<Span> alive;
    std::vector<int64_t> reboot_jumps;
  };
  void SaveReplayIndex(const ReplayIndex & index, const std::string & path);  // 失敗は std::runtime_error
  // 読めない、キーが足りない、型が違う、end_ns < start_ns のときは nullopt。error があれば理由を入れる
  std::optional<ReplayIndex> LoadReplayIndex(const std::string & path, std::string * error = nullptr);
  }  // namespace rabbits_gui
  ```
  YAML のキーは構造体のメンバ名と同じ。`alive` は `{start_ns: ..., end_ns: ...}` の並び、`reboot_jumps` は整数の並び。

- [ ] **Step 1: 失敗するテストを書く**

| テスト名 | 内容 | 期待 |
|---|---|---|
| `RoundTrip` | `start_ns = 1796307469864720539`、`end_ns = 1796308186953526221`、`alive` 2 つ、`reboot_jumps` 2 つ、`source_bag = "20261203-000057"` を保存して読む | 全メンバが一致（ns の桁が落ちない） |
| `EmptyListsRoundTrip` | `alive` と `reboot_jumps` が空 | 読めて、どちらも空 |
| `MissingFileReturnsNullopt` | 無いパス | `nullopt`、`error` が空でない |
| `BrokenYamlReturnsNullopt` | `"alive: [1, 2"` と書いたファイル | `nullopt` |
| `MissingKeyReturnsNullopt` | `end_ns` を消したファイル | `nullopt`、`error` に `end_ns` を含む |
| `EndBeforeStartReturnsNullopt` | `end_ns < start_ns` | `nullopt` |
| `SaveToUnwritablePathThrows` | 無いフォルダの下のパス | `std::runtime_error` |

- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`、ヘッダが無くて失敗）
- [ ] **Step 3: 実装する**（yaml-cpp。`rabbits_gui_core` に `src/core/replay_index.cpp` を足し、`yaml-cpp` をリンクする）
- [ ] **Step 4: テストが通ることを確かめる**（`WS_TEST rabbits_gui`、7 件）
- [ ] **Step 5: Commit**（`再生用 bag の索引の読み書きを追加する`）

---

### Task 3: 焼き込み `RunBake` と実行ファイル `replay_bake`

**Files:**
- Create: `include/rabbits_gui/core/replay_bake.hpp`（`DefaultOutputUri` / `RunBake`）、`src/core/replay_bake.cpp`、`src/node/replay_bake_node.cpp`（main）
- Modify: `include/rabbits_gui/types/replay_types.hpp`（`BakeOptions` / `BakeStatus` / `BakeReport` を足す）
- Modify: `CMakeLists.txt`
- Test: `test/test_replay_bake.cpp`

**Interfaces:**
- Consumes: `BagScanner` / `ScanConfig` / `MessageKind`（Task 1）、`ReplayIndex` / `SaveReplayIndex` / `LoadReplayIndex` / `REPLAY_INDEX_FILE`（Task 2）
- Produces:
  ```cpp
  namespace rabbits_gui
  {
  struct BakeOptions
  {
    std::string bag_uri;      // 元の bag のフォルダ
    std::string output_uri;   // 空なら DefaultOutputUri(bag_uri)
    bool force = false;
    ScanConfig scan;
    std::string alive_topic = "/joint_states";
    std::string reboot_topic = "/firmware_reboot";
  };
  enum class BakeStatus { BAKED, UP_TO_DATE };
  struct BakeReport
  {
    BakeStatus status;
    std::string output_uri;
    ReplayIndex index;
    uint64_t messages_written = 0;
  };
  // 末尾の / を除き、".replay" を付ける。"bag/20261203-000057/" → "bag/20261203-000057.replay"
  std::string DefaultOutputUri(const std::string & bag_uri);
  // 失敗は std::runtime_error（メッセージに原因を書く）
  BakeReport RunBake(const BakeOptions & options);
  }  // namespace rabbits_gui
  ```
  実行ファイル `replay_bake`（ノード名 `replay_bake`）。パラメータ `bag`（必須）、`output`（既定 `""`）、`force`（既定 `false`）。成功で終了コード 0、失敗で 1。成功時は、出力先、残した長さ、落とした長さ、生きていた区間の数、復電の数を INFO で出す。

決めたこと:

- 読むのは 2 回。1 回目は時刻とトピック名だけを見て `BagScanner` に入れる。2 回目は `reader.seek(start_ns)` してから全部を書く。
- 出力の storage は元の bag と同じ（`reader.get_metadata().storage_identifier`）。トピックは `reader.get_all_topics_and_types()` をそのまま（QoS を含む）、メッセージの定義は `reader.get_all_message_definitions()` から取り、`writer.create_topic(トピック, 定義)` で渡す。メッセージは `SerializedBagMessage` をそのまま `write` する（中身を復号しない。`recv_timestamp` と `send_timestamp` を変えない）。
- 索引は最後に書く。`source_bag` は元の bag のフォルダ名、`dropped_ns = start_ns − first_ns`。
- 出力先がすでにあるとき:
  1. 索引が読めて、`bake_version` と `source_bag` が一致し、`force` でなければ、何もせず `UP_TO_DATE`。
  2. それ以外で、フォルダの中身が `metadata.yaml`、`*.mcap`、`replay_index.yaml` だけなら、消して作り直す。
  3. それ以外のファイルやフォルダが 1 つでもあれば、何も消さずに例外（メッセージにそのファイル名）。
- `output_uri` が `bag_uri` と同じ場所を指すときは例外。元の bag が空（メッセージ 0）のときも例外。
- 設計書 7 節の「パラメータファイルの中身のハッシュ」の照合は、焼き込みがパラメータファイルを受けるようになる 4 段目で足す。1 段目では `bake_version` と `source_bag` だけを比べる。

- [ ] **Step 1: 失敗するテストを書く**

  テストの中で `rosbag2_cpp::Writer` で小さな bag を一時フォルダに作る（補助関数 `MakeBag(dir, {{topic, t_ns}, ...}, max_bagfile_size = 0)`。型は全トピック `std_msgs/msg/Empty`、中身はメッセージごとに違う 8 バイト）。出力は `rosbag2_cpp::Reader` で読み戻す。

| テスト名 | 内容 | 期待 |
|---|---|---|
| `DefaultOutputUriStripsSlash` | `"a/b/"`、`"a/b"` | どちらも `"a/b.replay"` |
| `CopiesOnlyAfterLastJump` | `/x` を 0〜2 秒に 3 つ、100 秒の飛び、`/x` を 3 つ | 出力は後ろの 3 つだけ。トピック名、`recv_timestamp`、中身のバイト列が元と一致。`messages_written == 3` |
| `WritesIndex` | `/joint_states` の区間 1 つと `/firmware_reboot` 1 つ（区間の始点 + 0.98 秒）、前に飛び | 索引の `start_ns` / `end_ns` / `dropped_ns` / `alive` / `reboot_jumps` / `source_bag`（フォルダ名）が期待どおり。`reboot_jumps[0] == alive[0].start_ns` |
| `NoAliveTopicStillBakes` | `/x` だけの bag | 成功。`alive` と `reboot_jumps` が空 |
| `SecondRunIsUpToDate` | 2 回続けて実行 | 2 回目が `UP_TO_DATE`。出力の mcap の更新時刻が変わらない |
| `ForceRebakes` | 2 回目を `force = true` | `BAKED` |
| `IncompleteOutputIsRebuilt` | 出力フォルダに `metadata.yaml` と空の `x_0.mcap` だけを置いてから実行 | `BAKED`。読み戻せる |
| `ForeignFileInOutputIsRefused` | 出力フォルダに `notes.txt` を置いてから実行 | `std::runtime_error`（メッセージに `notes.txt`）。`notes.txt` が残っている |
| `SourceBagIsUntouched` | 実行の前後で、元の bag のフォルダのファイル名・大きさ・更新時刻を比べる | 全部同じ |
| `ReadsSplitBag` | `max_bagfile_size` を小さくして 3 ファイル以上に分かれた bag（メッセージ 300） | 出力が 300 メッセージ |
| `KeepsMessageDefinitions` | 出力の `get_all_message_definitions()` | 元の bag と同じ数、同じトピックの型名 |
| `MissingBagThrows` | 無いフォルダ | `std::runtime_error` |
| `OutputSameAsInputThrows` | `output_uri = bag_uri` | `std::runtime_error`。元の bag が残っている |

- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
- [ ] **Step 3: `RunBake` と `DefaultOutputUri` を実装する**（`rabbits_gui_core` に足し、`rosbag2_cpp` と `rosbag2_storage` を依存に入れる）
- [ ] **Step 4: `replay_bake` の main を書き、`lib/rabbits_gui` にインストールする**
- [ ] **Step 5: テストが通ることを確かめる**（`WS_TEST rabbits_gui`、13 件）
- [ ] **Step 6: 手元の bag で確かめる**

  ```bash
  docker exec ws_dev bash -lc \
    "cd ~/rabbits_ws && source install/setup.bash && time ros2 run rabbits_gui replay_bake --ros-args -p bag:=bag/20261203-000057 && \
     cat bag/20261203-000057.replay/replay_index.yaml && ros2 bag info bag/20261203-000057.replay | head -8"
  ```
  Expected: 30 秒以内。Duration が約 717 秒。索引の `alive` が 1 つで長さ約 164.8 秒、`reboot_jumps` が 1 つで `alive[0].start_ns` と同じ。もう一度走らせると「up to date」で即終了。
  `bag/20261201-001923` でも走らせる。Expected: `alive` が 3 つ（約 10.2、591.8、36.0 秒）、`reboot_jumps` が 3 つで各区間の始点。
  元の bag のフォルダが変わっていないこと（`ls -l` の大きさと時刻）。

- [ ] **Step 7: Commit**（`bag の焼き込み replay_bake を追加する`）

---

### Task 4: `PlaybackModel`（パネルの判断）

**Files:**
- Create: `include/rabbits_gui/core/playback_model.hpp`、`src/core/playback_model.cpp`（`rabbits_gui_core` に足す）
- Modify: `CMakeLists.txt`
- Test: `test/test_playback_model.cpp`

**Interfaces:**
- Consumes: `ReplayIndex`、`Span`
- Produces:
  ```cpp
  namespace rabbits_gui
  {
  class PlaybackModel
  {
  public:
    static constexpr int SLIDER_MAX = 10000;
    static constexpr int64_t PRE_ROLL_NS = 1'000'000'000;    // 復電のジャンプ先の 1 秒前へ飛ぶ
    static constexpr int64_t PREV_GRACE_NS = 2'000'000'000;  // 着地から 2 秒以内の「前へ」は、もう 1 つ前へ
    static constexpr int64_t NEXT_EPS_NS = 200'000'000;
    static constexpr double END_MARGIN_S = 0.3;              // 終点のこの手前（速度が 1 より速ければ × 速度）で止める

    explicit PlaybackModel(const ReplayIndex & index);
    int64_t start_ns() const;
    int64_t end_ns() const;
    int SliderFromTime(int64_t t_ns) const;    // 範囲外は 0 / SLIDER_MAX に丸める。長さ 0 なら常に 0
    int64_t TimeFromSlider(int value) const;   // 0 → start_ns、SLIDER_MAX → end_ns
    // 着地する時刻 = max(start_ns, ジャンプ先 − PRE_ROLL_NS)。無ければ nullopt
    std::optional<int64_t> NextJump(int64_t now_ns) const;   // 着地が now + NEXT_EPS_NS より後の、最初のもの
    std::optional<int64_t> PrevJump(int64_t now_ns) const;   // 着地が now − PREV_GRACE_NS より前の、最後のもの
    bool AtEnd(int64_t now_ns, double rate) const;  // now >= end − max(END_MARGIN_S, END_MARGIN_S × rate) 秒
    std::string FormatElapsed(int64_t t_ns) const;  // 始点からの経過 "mm:ss.s"。範囲外は丸める
    std::string FormatLength() const;               // 全体の長さ。同じ書式
    const std::vector<Span> & alive() const;
    const std::vector<int64_t> & jump_marks() const;  // スライダーの上に印を描く時刻（ジャンプ先そのもの）
  };
  }  // namespace rabbits_gui
  ```

- [ ] **Step 1: 失敗するテストを書く**（索引は `start = S(1000)`、`end = S(1717)`、ジャンプ先 `S(1227)`、`S(1400)`、`S(1600)` を基本にする）

| テスト名 | 期待 |
|---|---|
| `SliderEndsMapToStartAndEnd` | `SliderFromTime(S(1000)) == 0`、`SliderFromTime(S(1717)) == 10000`、`TimeFromSlider(0) == S(1000)`、`TimeFromSlider(10000) == S(1717)` |
| `SliderRoundTripWithinOneStep` | 任意の時刻 `t` で、`TimeFromSlider(SliderFromTime(t))` と `t` の差が 717 秒 / 10000 以内 |
| `SliderClampsOutOfRange` | `SliderFromTime(S(0)) == 0`、`SliderFromTime(S(9999)) == 10000` |
| `ZeroLengthIndexNeverDivides` | `start == end` の索引で `SliderFromTime(任意) == 0`、`TimeFromSlider(5000) == start` |
| `NextJumpLandsOneSecondBefore` | `NextJump(S(1000)) == S(1226)` |
| `NextJumpSkipsTheOneJustLanded` | `NextJump(S(1226)) == S(1399)` |
| `NextJumpNoneAfterLast` | `NextJump(S(1650)) == nullopt` |
| `PrevJumpWithinGraceGoesOneBack` | `PrevJump(S(1400)) == S(1226)`（着地 `S(1399)` から 1 秒しか経っていない） |
| `PrevJumpAfterGraceRestartsCurrent` | `PrevJump(S(1405)) == S(1399)` |
| `PrevJumpNoneBeforeFirst` | `PrevJump(S(1100)) == nullopt` |
| `JumpNearStartClampsToStart` | ジャンプ先が `S(1000.5)` だけの索引で、`PrevJump(S(1010)) == S(1000)`（始点で下限）、`NextJump(S(1000)) == nullopt`（着地が今と同じ） |
| `NoJumpsGivesNullopt` | `reboot_jumps` が空の索引で、`NextJump` も `PrevJump` も `nullopt` |
| `AtEndUsesRate` | `AtEnd(S(1716.6), 1.0) == false`、`AtEnd(S(1716.8), 1.0) == true`、`AtEnd(S(1716.6), 2.0) == true`、`AtEnd(S(1716.6), 0.25) == false` |
| `FormatElapsed` | `FormatElapsed(S(1000)) == "00:00.0"`、`FormatElapsed(S(1192.4)) == "03:12.4"`、`FormatLength() == "11:57.0"`、範囲外は `"00:00.0"` / `"11:57.0"` |

- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
- [ ] **Step 3: 実装する**
- [ ] **Step 4: テストが通ることを確かめる**（14 件）
- [ ] **Step 5: Commit**（`再生パネルの判断 PlaybackModel を追加する`）

---

### Task 5: `PlayerClient`（rosbag2 のプレーヤーのサービスを呼ぶ）

**Files:**
- Create: `include/rabbits_gui/node/player_client.hpp`、`src/node/player_client.cpp`（ライブラリ `rabbits_gui_player`、STATIC、`POSITION_INDEPENDENT_CODE ON`）
- Modify: `CMakeLists.txt`
- Test: `test/test_player_client.cpp`

**Interfaces:**
- Consumes: なし（rosbag2_interfaces の `Seek` / `Pause` / `Resume` / `SetRate` / `Burst` / `IsPaused` / `GetRate`）
- Produces:
  ```cpp
  namespace rabbits_gui
  {
  class PlayerClient
  {
  public:
    static constexpr uint64_t BURST_MESSAGES = 60;  // 一時停止中のシークのあとに送る数（約 0.1 秒ぶん）

    explicit PlayerClient(
      rclcpp::Node::SharedPtr node, const std::string & player_node = "/rosbag2_player");
    bool Available() const;       // seek のサービスが見えているか
    void Seek(int64_t t_ns);      // 一時停止中なら、seek が成功したあと Burst(BURST_MESSAGES)
    void SetPaused(bool paused);  // true → pause、false → resume
    void SetRate(double rate);
    void Refresh();               // is_paused と get_rate を問い合わせる
    bool paused() const;          // 最後に分かっている状態。初期値 true
    double rate() const;          // 初期値 1.0
  };
  }  // namespace rabbits_gui
  ```

決めたこと:

- どの呼び出しも待たない（非同期。応答はコールバックで受ける）。rviz は GUI のスレッドでノードを回すので、応答を待つと固まる。
- `Available()` が false のとき、`Seek` / `SetPaused` / `SetRate` / `Refresh` は何もしない（落ちない、例外を出さない）。
- `paused()` と `rate()` は、応答を受けたときに更新する（`pause` / `resume` の応答で true / false、`set_rate` が成功したらその値、`is_paused` / `get_rate` の応答の値）。

- [ ] **Step 1: 失敗するテストを書く**

  テストの中に偽のプレーヤー（ノード名 `rosbag2_player`。7 つのサービスを持ち、受けた要求を記録する。`paused` と `rate` を内部に持つ）を作り、`PlayerClient` のノードと一緒に `SingleThreadedExecutor` で、条件が満たされるか 2 秒経つまで `spin_some` する。

| テスト名 | 内容 | 期待 |
|---|---|---|
| `UnavailableWithoutPlayer` | 偽プレーヤーなし | `Available() == false`。`Seek` / `SetPaused` / `SetRate` / `Refresh` を呼んでも例外が出ない |
| `SeekSendsTime` | `Seek(1796307469864720539)` | 偽プレーヤーが受けた時刻が `sec = 1796307469`、`nanosec = 864720539` |
| `SeekWhilePausedBursts` | 偽プレーヤーが一時停止中。`Refresh()` のあと `Seek(t)` | `seek` のあとに `burst` が 1 回、`num_messages == 60` |
| `SeekWhilePlayingDoesNotBurst` | 偽プレーヤーが再生中。`Refresh()` のあと `Seek(t)` | `burst` が呼ばれない |
| `FailedSeekDoesNotBurst` | 偽プレーヤーが `success = false` を返す | `burst` が呼ばれない |
| `SetPausedCallsPauseAndResume` | `SetPaused(false)` → `SetPaused(true)` | `resume` 1 回、`pause` 1 回。`paused()` が false → true |
| `SetRateUpdatesRate` | `SetRate(0.25)` | 偽プレーヤーが 0.25 を受ける。`rate() == 0.25` |
| `RefreshReadsState` | 偽プレーヤーが再生中、速度 2.0 | `Refresh()` のあと `paused() == false`、`rate() == 2.0` |
| `PlayerDisappears` | 偽プレーヤーを破棄 | `Available()` が false になり、`Seek` を呼んでも例外が出ない |

- [ ] **Step 2: テストが失敗することを確かめる**（`WS_TEST rabbits_gui`）
- [ ] **Step 3: 実装する**（`rabbits_gui_player` を作り、`rclcpp` と `rosbag2_interfaces` を依存に入れる）
- [ ] **Step 4: テストが通ることを確かめる**（9 件。3 回続けて走らせて、どれも通ること）
- [ ] **Step 5: Commit**（`rosbag2 のプレーヤーを操作する PlayerClient を追加する`）

---

### Task 6: 再生パネル `PlaybackPanel`、rviz 設定、表示の launch

**Files:**
- Create: `include/rabbits_gui/panel/playback_panel.hpp`、`src/panel/playback_panel.cpp`、`plugins_description.xml`、`rviz/gamma_replay.rviz`、`launch/gamma_replay_view.launch.py`
- Modify: `CMakeLists.txt`、`package.xml`、`README.md`

**Interfaces:**
- Consumes: `PlaybackModel`（Task 4）、`PlayerClient`（Task 5）、`LoadReplayIndex`（Task 2）
- Produces:
  - rviz のパネル。プラグイン名 `rabbits_gui/PlaybackPanel`、クラス `rabbits_gui::PlaybackPanel`（`rviz_common::Panel` の派生）、ライブラリ `rabbits_gui_panels`（SHARED、`AUTOMOC ON`、`rabbits_gui_core` と `rabbits_gui_player` をリンク）。`pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)` で登録する。
  - 索引のパスは、rviz2 のノードのパラメータ `replay_index`（文字列、既定 `""`）で受ける。パネルが `onInitialize()` で、未宣言なら宣言してから読む。
  - `launch/gamma_replay_view.launch.py`。引数 `replay_index`（既定 `""`）、`rviz_config`（既定 `rviz/gamma_replay.rviz`）。
  - `rviz/gamma_replay.rviz`。

決めたこと:

- パネルの中身: ボタン 5 つ（頭へ、前の復電、再生 / 一時停止、次の復電）と速度の選択（0.1 / 0.25 / 0.5 / 1 / 2 倍）、時刻の表示（`FormatElapsed` / `FormatLength`）、bag の名前（索引の `source_bag`）、スライダー（`0`〜`SLIDER_MAX`）、スライダーの上に帯（生きていた区間）と印（`jump_marks`）。
- 現在の時刻は、rviz2 のノードの時計（sim time）から取る。`/clock` は自分で購読しない。
- 100 ms ごとの周期処理: 時刻の表示とスライダーを更新（ドラッグ中はスライダーを動かさない）。再生中で `AtEnd(now, rate)` なら `SetPaused(true)`。5 回に 1 回 `Refresh()`。`Available()` と索引の有無で、ボタンとスライダーを有効 / 無効にする。
- スライダー: ドラッグ中は時刻の表示だけを動かし、離したときに `Seek(TimeFromSlider(値))`。
- 再生 / 一時停止: 一時停止中で `AtEnd` なら、`Seek(start_ns)` してから `SetPaused(false)`。それ以外は `SetPaused(!paused())`。
- 前 / 次の復電: `PrevJump` / `NextJump` が値を返せば `Seek`。`nullopt` のときはボタンを無効にする。
- 頭へ: `Seek(start_ns)`。
- 速度: 選んだら `SetRate`。`Refresh()` で得た速度が選択肢に無い値なら、その値を選択肢に足して選ぶ。
- 索引が読めないとき（パスが空、ファイルが無い、壊れている）: 「索引なし」と理由を表示し、全部を無効にする。rviz は落ちない。
- 設計書 9.3 の「シークのたびに TFTrajectory の表示を入れ直す」は、軌跡を足す 5 段目で入れる。1 段目では入れない。
- `gamma_replay.rviz`: 既存の `gamma.rviz` の表示（Grid、Command、Actual、TF は切）と視点をそのまま写し、固定フレームは `base_footprint`、パネルに `rabbits_gui/PlaybackPanel` を足す。パネルは起動時に、ウィンドウの下に全幅で付いていること。保存された配置にパネルの記録が無いときに、パネル自身が下のドックへ移る形を第一案にする。rviz の配置の復元に上書きされて下に付かないときは、ユーザーに一度だけ手で下へ移して設定を保存してもらう。
- `gamma_replay_view.launch.py`: `SetParameter('use_sim_time', True)` で包んで、`gamma_rviz.launch.py` を `rviz:=false` で include し、rviz2（`-d rviz_config`、パラメータ `replay_index`）を起動する。rviz2 が終わったら launch 全体を終える。

- [ ] **Step 1: ビルドの設定を足す**

  `package.xml`: `<depend>rviz_common</depend>`、`<depend>pluginlib</depend>`、`<build_depend>qtbase5-dev</build_depend>`、`<exec_depend>libqt5-core</exec_depend>`、`<exec_depend>libqt5-gui</exec_depend>`、`<exec_depend>libqt5-widgets</exec_depend>`。
  `CMakeLists.txt`: `find_package(Qt5 REQUIRED COMPONENTS Widgets)`、`rabbits_gui_panels`、プラグインの登録、ライブラリと `plugins_description.xml` のインストール。

- [ ] **Step 2: `PlaybackPanel` を実装する**
- [ ] **Step 3: `gamma_replay.rviz` と `gamma_replay_view.launch.py` を書く**
- [ ] **Step 4: ビルドとリンターが通ることを確かめる**

  Run: `WS_TEST rabbits_gui`
  Expected: 既存と Task 1〜5 のテスト、リンター（uncrustify、cppcheck、flake8、pep257、xmllint、lint_cmake）が全部通る。

- [ ] **Step 5: 画面で確かめる**（GUI の口を持つコンテナ、Xvfb）

  ```bash
  source /opt/ros/jazzy/setup.bash && source ~/rabbits_ws/install/setup.bash && export ROS_DOMAIN_ID=77 DISPLAY=:99
  B=~/rabbits_ws/bag/20261203-000057.replay
  ros2 launch rabbits_gui gamma_replay_view.launch.py replay_index:=$B/replay_index.yaml &
  ros2 bag play $B --loop --clock 100 --start-paused --disable-keyboard-controls \
    --read-ahead-queue-size 5000 --remap /joint_states:=/motor_joint_states &
  ```
  確かめること（サービスは `ros2 service call /rosbag2_player/...` で外からも呼べる。時刻は索引の `alive[0].start_ns` を基準にする）:

  1. `SHOT panel-start`: パネルが下に全幅で付き、時刻が `00:00.0 / 11:57.1`、帯が 1 本（全体の約 32〜55 % の位置）、印が 1 つ、再生ボタンが「再生」の表示。
  2. 生きていた区間の頭 + 20 秒へ `seek` → `resume` → 3 秒後に `SHOT panel-playing`: 時刻が進み、スライダーのつまみが帯の中にあり、モデルが表示されている。
  3. 区間の頭 + 5 秒へ `seek`（巻き戻し）→ 2 秒後に `SHOT panel-rewind`: 時刻が戻り、モデルが表示されている。launch のログに robot_state_publisher の「Moved backwards in time」が出ている。
  4. 終点の 4 秒前へ `seek` → 8 秒待つ → `SHOT panel-end`: 時刻が終点の手前で止まり、再生ボタンが「再生」の表示。`is_paused` が true。
  5. プレーヤーを止める（`pkill -f "ros2 bag play"`）→ 2 秒後に `SHOT panel-noplayer`: ボタンとスライダーが無効。rviz2 が生きている。
  6. `replay_index:=/tmp/none.yaml` で起動し直す → `SHOT panel-noindex`: 「索引なし」の表示で無効。rviz2 が生きている。

- [ ] **Step 6: README を直す**

  `README.md`（テンプレートの章立てのまま）: 「構成」の表に `replay_bake`、`PlaybackPanel`、`launch/gamma_replay_view.launch.py`、`rviz/gamma_replay.rviz` を足す。「インターフェース」に、`replay_bake` のパラメータ表、再生用 bag と索引の中身、`gamma_replay_view.launch.py` の引数、`PlaybackPanel` が使うサービスとパラメータを足す。「使い方」に、焼き込みと再生の手順を足す。「運用上の注意」に、sim time が必須であること、元の bag は書き換えないこと、出力先は `<元の bag 名>.replay` であることを足す。「設計方針」に、内部状態を持つ計算は焼き込みで済ませること、再生は rosbag2 のプレーヤーに任せることを足す。パッケージの説明（1 行目と `package.xml` の `<description>`）に「bag の再生」を足す。

- [ ] **Step 7: Commit**（`bag の再生パネルと表示の launch を追加する`）

---

### Task 7: 再生の launch `gamma_replay.launch.py`（rabbits_bringup）と通しの確認

**Files:**（リポジトリは rabbits_bringup）
- Create: `launch/gamma_replay.launch.py`
- Modify: `README.md`

**Interfaces:**
- Consumes: 実行ファイル `replay_bake`（Task 3）、`gamma_replay_view.launch.py`（Task 6）
- Produces: `ros2 launch rabbits_bringup gamma_replay.launch.py bag:=<元の bag のフォルダ>`

決めたこと:

- 引数: `bag`（必須。既定値なし）、`rate`（既定 `1.0`）、`force_bake`（既定 `false`）。
- 出力先は launch の中で `bag` から作る（末尾の `/` を除いて `.replay` を付ける。`DefaultOutputUri` と同じ決まり）。
- 順番: `replay_bake`（パラメータ `bag`、`force` = `force_bake`）を起動し、終了コード 0 で終わったら、プレーヤーと `gamma_replay_view.launch.py`（`replay_index:=<出力先>/replay_index.yaml`）を起動する。0 以外なら launch 全体を終える。
- プレーヤー: `ros2 bag play <出力先> --loop --clock 100 --start-paused --disable-keyboard-controls --rate <rate> --read-ahead-queue-size 5000 --remap /joint_states:=/motor_joint_states`。一時停止で始まり、再生はパネルから。
- プレーヤーが終わったら launch 全体を終える（rviz2 が終わったときは、Task 6 の launch が終える）。

- [ ] **Step 1: launch を書く**
- [ ] **Step 2: ビルドとリンターが通ることを確かめる**

  Run: `WS_TEST rabbits_bringup`
  Expected: flake8、pep257 を含めて全部通る。

- [ ] **Step 3: 通しで確かめる**（GUI の口を持つコンテナ、Xvfb。再生用 bag は `ws_dev` で焼いてから。読み取り専用のマウントでは焼けない）

  1. `ws_dev` で `bag/20261203-000057.replay` を消してから、`ros2 launch rabbits_bringup gamma_replay.launch.py bag:=bag/20261203-000057` を画面なし（`DISPLAY` 未設定）で走らせ、焼き込みが走って再生用 bag ができること、rviz2 が画面なしで落ちたあと launch 全体が終わることを見る。
  2. GUI の口を持つコンテナで同じコマンド（焼き込みは「up to date」で飛ぶ）→ `SHOT replay-1203`: パネルが出ていて、一時停止で始まっている。
  3. 設計書 11 節の確認: 生きていた区間の中で、先へ 100 秒、戻って 90 秒、一時停止中に 50 秒先、の順に `seek` し、どれも 1 秒以内に `/tf` の `actual/*` と `command/*` の時刻が飛んだ先になる（時刻を読む確認用のスクリプトは使い捨てでよい。リポジトリに入れない）。
  4. `bag:=bag/20261201-001923` で起動 → `SHOT replay-1201`: 帯が 3 本、印が 3 つ。
  5. `bag:=bag/none` で起動: `replay_bake` がエラーを出し、launch 全体が終わる。rviz2 は起動しない。

- [ ] **Step 4: README を直す**

  `README.md`（テンプレートの章立てのまま）: launch の一覧に `gamma_replay.launch.py` と引数の表、「使い方」に 1 行のコマンドを足す。

- [ ] **Step 5: ユーザーに実物を見てもらう**

  ユーザーの Dev Container（デスクトップに画面が出る）で `ros2 launch rabbits_bringup gamma_replay.launch.py bag:=bag/20261203-000057` を走らせてもらい、スライダー、再生 / 一時停止、速度、前 / 次の復電を触ってもらう。パネルが下に付いていないときは、一度だけ下へ移して設定を保存してもらい、`rviz/gamma_replay.rviz` に取り込む。

- [ ] **Step 6: Commit**（rabbits_bringup: `bag を再生する launch を追加する`。Step 5 で rviz 設定を取り込んだら、rabbits_gui も別にコミットする）
