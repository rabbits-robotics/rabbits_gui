# rosbag の再生ビューア（rviz で Ref / Cmd / Act、モータごとのグラフ、スライダー）設計

2026-12-05。対象リポジトリ: rabbits_gui（焼き込みツール、ノード 2 つ、rviz パネル 2 つ、rviz 設定、launch）、rabbits_bringup（再生の launch）、rabbits_msgs（`MotorStatus`）、rabcl_ros2（変換）、rabbits_bridge（発行）、rabcl（車輪 → 車体速度）、rabbits_sim（ライブラリの公開、ファームとの差の解消）、rabbits_description（単色のモデル）、rabbits_ws（Dev Container）、機体管理リポジトリ gamma（`pi/gamma_record.sh` の記録トピック）。

> **Ref（3 体目のモデル）はやめた（2026-12-05）。** 焼き込みで Ref を計算する所まで作り、実際の bag で確かめたところ、無限回転を使うたびに Ref と Cmd の首 Yaw が約 0.3 rad ずつずれて溜まった。実ファームは、無限回転をやめた瞬間に胴体の向きの推定を固定する。Ref は bag の時刻（PC が指令を出した時刻）で固定し、実ファームは指令が届いた時刻で固定するので、通信の遅れのあいだに胴体が回ったぶん、固定される値が違う（指令を 40 ms 遅らせて渡すと差はほぼ消えたが、1 ms で約 0.008 rad 変わるので、決め打ちの遅れでは合わせ切れない）。この文書の Ref に関する所（2 節のゴール、4 節の Ref の 2 つの選択、5 節と 6 節の図、7 節の 2、8.5 節の公開と IMU の口、8.6 節、9.5 節の Ref の 1 組、11 節の Ref の確認）は、作らなかった設計として残す。表示するのは Cmd と Act の 2 体。

## 0. 用語

| 名前 | 何か |
|---|---|
| **Ref** | 上位コントローラの指令（`reference_command`）を、偽ファーム（rabbits_sim の `GammaModel`）に通して得た「理想どおりならこう動く」関節の指令。胴体の向きだけは、実ファームと同じく実測（IMU と首の実角）から取る（4 節） |
| **Cmd** | 実ファームがモータに出していた指令（`motor_commands`） |
| **Act** | モータのフィードバック（`joint_states`）と IMU |
| **元の bag** | Pi の gamma_record が記録した bag |
| **焼き込み** | 元の bag から、再生用の bag（時計の飛びを除き、Ref とオドメトリを足したもの）と索引を作る前処理 |
| **再生用 bag** | 焼き込みの出力 |

## 1. 目的

接地のあと、bag を開いて「機体がどう動いたか」を見直せるようにする。いまは `ros2 bag play --rate` と `ros2 topic echo --csv` と awk の手作業で、数字は出せるが動きが見えない。

- 機体の動きは **ロボットモデル**で見る。Ref / Cmd / Act の 3 体を重ね、ずれを目で拾う。
- モデルで見えないもの（モータごとのトルク / 電流、温度）は **グラフ**で見る。
- 見たい場面へ **スライダー**で行き来する。復電の瞬間へはボタンで飛ぶ。
- 操作者の入力（キーとマウス）と、モード、HP、熱量も同じ画面で見る。

## 2. ゴール・非ゴール・アンチゴール

ゴール:

- `ros2 launch rabbits_bringup gamma_replay.launch.py bag:=<元の bag のフォルダ>` の 1 行で、焼き込みから rviz の表示までが立ち上がる。
- rviz に Ref（単色の半透明）、Cmd（不透明）、Act（半透明）の 3 体が重なって出る。Displays のチェックで 1 体ずつ消せる。
- モータ 10 個（Yaw、Pitch、車輪 4、脚 4）のそれぞれに、トルク / 電流のグラフ 1 枚と温度のグラフ 1 枚、計 20 枚が rviz の 3D ビューに重ねて出る。直近の数秒が流れ、値が上限に近づくと線の色が変わる。
- モード、HP、熱量がテキストで出る。
- キーとマウスの入力が、キー配置の絵で出る（押しているキーが光る）。
- 再生パネルで、再生 / 一時停止、速度の変更、スライダーでのシーク、前 / 次の復電（`firmware_reboot`）へのジャンプができる。巻き戻しても、末尾まで再生したあとでも、モデルとグラフが飛んだ先に追従する。
- 元の bag にある時計の飛び（NTP 同期による約 23 時間の空白）は自動で除かれ、スライダーには出ない。
- 床の上の移動を、車輪の実測と IMU から計算したオドメトリで出す。3 体は同じ位置に重ねたまま一緒に動き、`base_footprint` の軌跡が直近 N 秒の線で出る。軌跡は参考程度の精度でよい。
- 温度とエラーコードが bag に入るようにする（今は bridge が捨てている）。
- 実装は C++（launch のみ `.launch.py`）。ロジックは gtest で検証する。

非ゴール（今回やらない）:

- モータの位置に色や数値を出す（3D のマーカー）。グラフの色で足りると決めた。
- グラフに bag 全体の波形を出す、複数の線を 1 枚に重ねる、区間を帯で塗る。拡大して細かく見るときは、再生用 bag を PlotJuggler で開く（PlotJuggler 用の設定ファイルは作らない）。
- モデルで見えるものの数値化（視点ずれ、脚の位置誤差、車輪速度）。
- 復電以外のイベントへのジャンプ（Space、しゃがみ、エラー、張り付きなど）。
- bag → CSV の書き出し。
- 実機につないだライブでの Ref とオドメトリ。どちらも内部状態を持つので、今回は焼き込みでだけ作る。内部状態を持たない表示（Cmd / Act、グラフ、テキスト、入力パネル）は、同じノードとパネルがライブでもそのまま動く形にしておく（ライブ用の launch と rviz 設定への組み込みは今回やらない）。
- beta など gamma 以外の機体。
- 正確なオドメトリ（車輪の滑りの補正、床の地図）。

アンチゴール（これが起きたら失敗）:

- PC 側に `GammaModel` 以外の「Reference → 関節角」の変換を新しく書く。Ref は偽ファームと同じコードを通す。
- rabbits_bridge に機体固有のコードや分岐が入る。rabcl に機体の値が入る。
- 自分たちのパッケージが jsk_rviz_plugins にビルド時に依存する（rviz の設定から実行時に使うだけにする。CI に jsk のビルドを持ち込まない）。
- 元の bag を書き換える、消す。
- スライダーで飛んだあと、Ref やオドメトリが「追いつくまで嘘の姿勢」になる。

## 3. 確かめたこと（2026-12-05 の試し）

Dev Container と同じイメージの使い捨てコンテナで、2026-12-03 の bag（`20261203-000057`）を使って確かめた。

| 項目 | 結果 |
|---|---|
| jsk_rviz_plugins | Jazzy の apt には無い。jsk_visualization の master（3.0.2）をソースビルドで約 2 分。依存（`jsk_ros1_ros2_compat`、`jsk_footstep_msgs`、`jsk_gui_msgs`、`jsk_hark_msgs`、`cv_bridge`、`image_publisher` など）は apt と rosdep で入る。`rosdep install -r` は `jsk_ros1_ros2_compat` を入れ損ねたので、明示して入れた |
| jsk_rviz_plugins の配布（2026-12-05 に確認） | ROS の配布リスト（rosdistro の Jazzy）に 3.0.2-1 が登録済みで、テスト用の apt（`ros2-testing`）にはバイナリがある。通常の apt にはまだ無く、同期を待っている |
| Plotter2D | `std_msgs/Float32` を 1 枚 1 本。20 枚で 22〜24 fps、0 枚で 28 fps（ソフトウェア描画、1600 × 900）。位置は 3D ビューの左上からの `left` / `top` で指定する。`auto color change` と `max color` がある。色は `(最新値 − min value) / (max value − min value)` で決まるので、負の値では変わらない。数値はグラフの中央に重ねて描かれ、位置は変えられない |
| テキスト | `jsk_rviz_plugin/OverlayText`（jsk の独自メッセージ）で日本語が出た。`jsk_rviz_plugin/String` は `std_msgs/String` を購読する（表示は未確認） |
| TFTrajectory | 動く。rviz の時刻で点をためて `duration` より古い点を捨てる作りで、巻き戻すと古い線が残り、古い位置から新しい位置へ直線が引かれる。`onDisable` / `onEnable` で線が消える |
| シーク | `ros2 bag play --clock 100` のサービス（`seek` / `pause` / `resume` / `toggle_paused` / `set_rate` / `play_next` / `burst`）で動く。**全ノードを `use_sim_time` にすると**、前後のシーク、一時停止中のシークとも、既存の 2 体表示の TF が 1 秒以内に追従した。sim time なしでは、巻き戻した時点で robot_state_publisher が関節の TF を出さなくなり、先へ飛んでも戻らない |
| 巻き戻しのあとの `imu_footprint_node` | 巻き戻した直後に 1 回、`actual/base_link → actual/imu_link` が引けずに「using identity」の警告が出る。すぐ引けるように戻り、首 Yaw が −2.57 rad の場面で、巻き戻す前と後の Act の胴体の傾きが一致した（ロール −5.39° / −5.37°、ピッチ −2.11° / −2.13°）。直す必要は無い（9.6） |
| `firmware_reboot` の遅れ | 2 本の bag の 4 回とも、`joint_states` が始まってから 0.98 秒後に出ている |
| 一時停止中のシーク | `/clock` は飛ぶが、メッセージが出ないので絵は変わらない |
| 末尾 | `ros2 bag play` は末尾でプロセスが終わり、サービスも消える。`rosbag2_transport::Player` をコンポーネントとして起動するとノードは残るが、末尾のあとの `seek` は「player is not playing」で効かない。`--loop` を付けると、末尾で頭に戻って再生が続き、サービスも残る。終点の手前で `pause` を掛けると終点で止まり、そこから `seek` で戻れた |
| 元の bag の中身 | 開始 34 秒後から 83,776 秒（約 23 時間）の空白。そのあと 717 秒の記録のうち、`joint_states` / `motor_commands` / `imu/data` があるのは 165 秒だけ（機体の電源が入っていた間）。ほかの時間は `reference_command` と `game_data_input` だけが 100 Hz で入っている |

## 4. 作り方の案と選んだもの

| 案 | 内容 | 良い点 | 悪い点 |
|---|---|---|---|
| **1（採用）** | rviz + jsk の Plotter2D + 自作の再生パネル | 1 つのウィンドウに全部入る。グラフがモデルと同じ画面の隅にある | グラフは直近の数秒だけ。1 枚 1 本。jsk をソースビルドで抱える。Qt のパネルを作る |
| 2 | rviz + PlotJuggler（PlotJuggler のスライダーで再配信して rviz を動かす） | スライダーとグラフを作らずに済む。bag 全体の波形が見える | グラフが別ウィンドウ。再配信で rviz が追従するかは未確認 |
| 3 | グラフ付きの再生パネルを全部自作 | 見た目を自由に決められる。区間の帯やクリックでのシークができる | Qt のコードが最も多い |

ユーザーが案 1 を選んだ。グラフが流れるだけであること、1 枚 1 本であることは承知のうえ（4 輪を 1 枚に重ねる必要は無い）。

Ref の見せ方も 2 案あった。A: 偽ファームに通して 3 体目のモデルにする。B: モデルにせず、矢印や面の記号で出す。ユーザーが A を選んだ。

Ref の胴体の向きの求め方も 2 案あった。実ファームは無限回転中、胴体の向きを IMU から取り、実際に回った分だけ首を逆に回す。偽ファームは IMU が無い前提で、指令の旋回速度を積分する。実機は回り始めの遅れや滑りで理想より少なくしか回らないので、偽ファームのままだと、その差が無限回転のたびに Ref の首の角度と脚の傾きの向きに溜まり、bag の最後まで Cmd / Act とずれ続ける。A: 焼き込みのとき、実測の胴体の向きを偽ファームに渡す（Ref は Cmd / Act と向きが揃い、差として見えるのは実ファームが理想と違う動きをした所だけになる）。B: 理想のまま（回転の差が首のずれとして溜まって見える）。ユーザーが A を選んだ。Ref は「指令だけから決まる理想」ではなく「実測の向きを知ったうえでの理想」になる。

軌跡の出し方は、A: 焼き込みで作った bag 全体の道筋を rviz 標準の Path で出す、B: jsk の TFTrajectory で直近 N 秒の尾を出す、の 2 案。ユーザーが B を選んだ（軌跡は参考なので）。

## 5. 全体の構成

```
元の bag ──► [replay_bake]  rabbits_gui
              時計の飛びより前を落とす / Ref を計算 / オドメトリを計算 / 索引を書く
                 │
                 ▼
            再生用 bag（元のトピックそのまま + /reference/motor_commands + /tf の odom → base_footprint）
            + replay_index.yaml（始点、終点、機体が生きていた区間、復電の時刻）
                 │
                 ▼
[rosbag2 のプレーヤー]  --clock、joint_states → motor_joint_states にリマップ
   │ /clock、各トピック                ▲ seek / pause / resume / set_rate / burst
   │                                   │
   │                          [再生パネル]  rviz のパネル（rabbits_gui）
   ▼
[既存の 2 体表示]  gamma_rviz.launch.py（ミキサー × 2、robot_state_publisher × 2、imu_footprint_node）
[Ref の 1 体]      ミキサー + robot_state_publisher（ns = reference、/reference/motor_commands から）
[motor_plot_node]  motor_joint_states と motor_status → モータごとの Float32
[status_text_node] reference_command と game_data_robot → テキスト
   ▼
[rviz2]  固定フレーム odom。RobotModel × 3、Plotter2D × 20、テキスト、TFTrajectory、再生パネル、入力パネル
```

全ノード（rviz2 を含む）を `use_sim_time: true` で起動する。

内部状態を持つ計算（Ref のランプ、オドメトリの積分）は、焼き込みで bag 全体を頭から通して済ませる。再生時のノードとパネルは「いま届いたメッセージを写すだけ」にして、どこへ飛んでも正しい絵になるようにする。

## 6. 画面

```
┌ rviz2 ─────────────────────────────────────────────────────────────┐
│ Displays │ [Yaw A  ][Yaw ℃  ]   モード: 無限回転 / リーン 左        │
│  Grid    │ [Pitch  ][Pitch ℃]   HP 180 / 200 | 熱量 40 / 90        │
│  Ref     │ [車輪FR ][車輪FR℃]                                      │
│  Cmd     │ [車輪FL ][車輪FL℃]          Ref（単色・半透明）          │
│  Act     │ [車輪BR ][車輪BR℃]          Cmd（不透明）                │
│  軌跡    │ [車輪BL ][車輪BL℃]          Act（半透明）                │
│  テキスト│ [脚 FR  ][脚 FR ℃]          が重なって床の上を動く       │
│  グラフ  │ [脚 FL  ][脚 FL ℃]          ～～ 軌跡（直近 N 秒）       │
│   × 20   │ [脚 BR  ][脚 BR ℃]                                      │
│          │ [脚 BL  ][脚 BL ℃]                                      │
├──────────┴─────────────────────────────────────────────────────────┤
│ 入力                    │ Bag 再生  20261203-000057                 │
│ [1][2][3][4][5]   ┌─┬─┐ │ [|◀][◀復電][▶/❚❚][復電▶][×0.5▾] 03:12/11:57│
│ [Tab][Q][W][E][R] │L│R│ │ ░░░░░░░░░▓▓▓▓▓▓▓▓▓▓▓░░░░░░░░░░░░░░░░░░░░ │
│ [A][S][D][F][G]   ├─┴─┤ │          ▲復電        ●                  │
│ [Shift][Z][X]...  │ ↗ │ │ ▓ = 機体が生きていた区間                  │
│ [Ctrl][Alt][Space]└───┘ │                                           │
└─────────────────────────┴───────────────────────────────────────────┘
```

実物に近い絵は、試しのスクリーンショット（リポジトリには入れていない）を参照。

- グラフは 3D ビューの左端に、縦 10 行 × 横 2 列（左がトルク / 電流、右が温度）で置く。Plotter2D の位置は左上からの座標なので、左端に置けばウィンドウの幅が変わっても崩れない。1 枚は 104 × 52 px 前後。
- テキストはグラフの右、3D ビューの上端。
- パネル 2 つは下に並べる。

## 7. 焼き込み `replay_bake`（rabbits_gui）

元の bag を読み、再生用 bag と索引を書くコマンド。rclcpp のノードとして作り、機体の定数は偽ファームと同じパラメータファイルで受ける。

入力:

- 元の bag のフォルダ（mcap）。
- パラメータ: rabbits_sim の `config/gamma.yaml`（偽ファームの定数）、rabbits_description の `config/gamma_linkage.yaml`（脚リンクの寸法）、rabbits_bridge の `config/gamma.yaml`（関節名とモード名の並び）。1 つ目と 3 つ目はノード名（`gamma_fake_node:` / `robot_bridge:`）で括ってあり、そのままでは `replay_bake` に届かない。launch が YAML を読み、要る項目だけを辞書で渡す。3 つのファイル自体は変えない。

出力:

- 再生用 bag: 元の bag と同じ階層の `<元の bag 名>.replay/`（例: `bag/20261203-000057.replay/`）。mcap。
- 索引: 再生用 bag のフォルダの中の `replay_index.yaml`。

すること:

1. **時計の飛びを除く。** 全トピックを時刻順に読み、隣り合うメッセージの間隔が 60 秒を超える所を「飛び」とする。最後の飛びより後のメッセージだけを残す。飛びが無ければ全部残す。残したメッセージは、トピック名も中身も受信時刻も変えずに書く。メッセージの定義（スキーマ）と QoS も、元の bag から写す（焼き込む環境に rabbits_msgs が無くても、再生用 bag を PlotJuggler で開けるように）。
2. **Ref を計算する。** `reference_command` を rabcl_ros2 の変換で共通プロトコルの下りの構造体（`ChassisVel` / `BodyPose` / `JointCmd` / `ModeCmd`）にし、`GammaModel` に渡す。bag の時刻で 100 Hz に `Update()` し、そのつど `GetMotorCommands()` の結果を `sensor_msgs/JointState` にして `/reference/motor_commands` に書く（`header.stamp` と受信時刻はそのティックの bag の時刻）。`reference_command` が途絶えたら、`GammaModel` の途絶監視に任せる。`reference_command` の間隔が 0.5 秒を超えたら、その間は `Update()` を回さない。
   - **機体が生きていた区間（下の 4）が始まるたびに、`GammaModel` を作り直す。** 実ファームは復電でコールドスタートするので、Ref も同じ時点で初期状態から始める（脚は止まった位置から、胴体の向きの積分は 0 から）。こうしないと、復電の瞬間に Ref だけが車高を保っていて、Cmd / Act との差が作り物になる。
   - **胴体の向きは実測を渡す。** `imu/data` の姿勢と、`joint_states` の首 Yaw / Pitch の実角を、ティックごとに `GammaModel` に渡す（8.5 で足す口）。`GammaModel` は実ファームと同じ分岐で、IMU が届いていて `stabilize` モードが入っていれば IMU から胴体の向きを取り、そうでなければ今までどおり旋回速度を積分する。IMU が届き始めたときは、実ファームと同じくその時点の推定につなぐ（`AnchorImu`）。IMU は直近 0.5 秒に届いていれば「届いている」とする。
   - 機体が止まっている区間でも、`reference_command` が流れていれば Ref は計算して書く（操作者が何を指令していたかが見える）。この間は IMU が無いので、旋回速度の積分になる。
   - `GammaModel` は時刻を `float` で持つので、渡す時刻は再生用 bag の始点からの秒にする（エポック秒を渡さない）。
3. **オドメトリを計算する。** `joint_states` の車輪 4 つの実測の角速度から、rabcl の新しい関数（8.4）で車体の並進速度を出す。向きは IMU のヨーから首 Yaw の関節角を引いたもの（IMU は Yaw と Pitch の先にあり、IMU が無効の間は `imu/data` が来ない）。IMU が直近 0.5 秒に無いときは、車輪から出した旋回速度を積分して向きにする。位置を積分し、`odom → base_footprint` を `tf2_msgs/TFMessage` で `/tf` に書く（`joint_states` を受けるたびに 1 つ）。`joint_states` の間隔が 0.1 秒を超えたら、その間は積分しない（位置は保つ）。始点は原点、向き 0。
   - 復電のたびに IMU のヨーの基準は 0 に戻る。IMU が届き始めた（途絶から戻った）ときは、その時点の向きの推定に IMU のヨーをつなぎ直し、向きが跳ばないようにする（ファームの `AnchorImu` と同じ考え方）。
   - 機体が止まっている区間でも、最後の位置の `odom → base_footprint` を 10 Hz で書き続ける。固定フレームが `odom` なので、これが無いと止まっている区間へ飛んだときに 3 体とも表示から消える。
   - 実装では、`odom → base_position`（位置だけ）と `base_position → base_footprint`（向きだけ）の 2 つに分けて書く。rviz の視点が `base_position` を追うと、位置だけを追い、機体が回っても画面は回らない。
   - **向きは車輪だけで出す（ユーザー決定、2026-12-05）。** 上の「向きは IMU のヨーから首 Yaw の関節角を引いたもの」は作ったうえでやめた。IMU と首の角度は別々に届くので、2 つの時刻のずれで、旋回中や首を振っている間の向きが ±0.03 rad 揺れて見える。車輪から出した旋回速度の積分だけにすると滑らかに見える。代わりに、滑りのぶんが向きに溜まる（12-03 の bag の終わりで、IMU を使った向きと約 2.9 rad 違う）。精度は参考程度でよいと決めてあるので、これを受け入れる。IMU を使う経路には、復電の直後に向きが跳ぶ問題（再起動直後の IMU は最初のサンプルだけヨーが 0）もあった。
   - 定数（車輪径、配置径、車輪の回転向き、旋回の符号）は、偽ファームの設定（rabbits_sim の `config/gamma.yaml`）から launch が渡す。手で `replay_bake` を起動するときは、`odom:=false` でオドメトリなしにできる。
4. **索引を書く。** 始点と終点の時刻、機体が生きていた区間（`joint_states` が 0.5 秒以内の間隔で続いている区間の始点と終点の組）、復電のジャンプ先の一覧、元の bag の名前、落とした時間の長さ、焼き込みの版。
   - 復電のジャンプ先は、`firmware_reboot` ごとに 1 つ。その `firmware_reboot` を含む「生きていた区間」の始点にする。`firmware_reboot` はファームの起動から約 1 秒遅れて出る（bridge が最初の SYSTEM フレームで出し、ファームが SYSTEM を初めて送るのが起動 1 秒後）ので、`firmware_reboot` の時刻そのものでは立ち上がりの頭を逃す。区間の始点から 3 秒より後の `firmware_reboot`（電源を切らない再起動）と、どの区間にも入らない `firmware_reboot` は、その時刻をジャンプ先にする。同じ始点に付く `firmware_reboot` が複数あっても、ジャンプ先は 1 つ。

そのほか:

- 再生用 bag がすでにあり、索引の「元の bag の名前」「焼き込みの版」「パラメータファイルの中身のハッシュ」が一致すれば、何もせずに終わる。`force` を付けたら作り直す。
- 元の bag は読むだけ。書き込みも削除もしない。
- 分割された bag（gamma_record は 500 MB ごとに分ける）も読めること。
- 2026-12-03 の bag（53 MB、約 20 万メッセージ）で、焼き込みが 30 秒以内に終わること。

ロジックはノードから切り離し、bag を使わずに gtest で検証する。

- 飛びの検出: 飛びなし、1 つ、2 つ（最後の後だけ残る）。
- 生きていた区間の抽出: 途切れ 1 回で 2 区間、短い途切れ（0.5 秒未満）はつながる。
- 復電のジャンプ先: 区間の頭の `firmware_reboot` は区間の始点になる、区間の途中の `firmware_reboot` はその時刻になる。
- Ref: 指令を与えたティック列に対して、`GammaModel` を直接回した結果と一致する。生きていた区間が 2 つあるとき、2 つ目の頭で脚が初期状態から始まる。無限回転中に実測の胴体の向きが理想より遅れて回る入力で、Ref の首 Yaw の指令が「視点の目標 − 実測の胴体の向き」になる（積分の値にならない）。
- オドメトリ: 前進だけ、横だけ、その場旋回（IMU あり / なし）、`joint_states` の途切れで位置が跳ばない、IMU のヨーが 0 に戻っても向きが跳ばない、止まっている区間でも TF が出続ける。

## 8. 既存パッケージへの変更

### 8.1 rabbits_msgs: `MotorStatus.msg`

```
# モータの状態のうち、sensor_msgs/JointState に入らないもの。配列は同じ長さで、同じ添字が同じ関節
std_msgs/Header header
string[] name           # URDF の関節名
float32[] temperature   # [℃]
uint8[] error           # 0 = 正常。意味はモータの種類ごと
```

### 8.2 rabcl_ros2

`Convert::MotorStatusToMsg(const rabcl::protocol::JointState * joints, uint8_t count, const std::vector<std::string> & names, rabbits_msgs::msg::MotorStatus & msg)`。`JointStatesToMsg` と同じ決まり（名前は番号から引く。知らない番号は飛ばして false）。テストも同じ形（既知、未知、空）。

### 8.3 rabbits_bridge

`robot_bridge_node`: `JOINT_STATE` を受けたら、`joint_states` に加えて `motor_status`（`rabbits_msgs/MotorStatus`、`header.stamp` は `joint_states` と同じ）も出す。機体固有のものは無い。README の出力トピックの表に 1 行足す。ファームウェアは変えない（温度とエラーコードはすでに送っている）。

- UART の通信量は変わらない。温度とエラーコードは `JOINT_STATE` の 1 関節 18 B の中にすでに入っていて、bridge が写すときに捨てているだけ。
- 周期は `joint_states` と同じ 100 Hz のままにする（間引かない。ユーザー決定）。bag の容量は、1 メッセージ約 400 B の概算で約 140 MB/h 増える（今の約 700 MB/h の 20 %）。

機体管理リポジトリ gamma の `pi/gamma_record.sh` の記録トピックに `/motor_status` を足す。Pi への反映（ビルドとサービスの入れ直し）と、実機で `ros2 topic hz /motor_status` が約 100 Hz であることの確認は、ユーザーと一緒に行う。

Pi が使う版は rabbits_bringup の `gamma.repos` が決めている。この段で Pi に上げるのは rabbits_msgs、rabcl_ros2、rabbits_bridge の 3 つだけにする。rabbits_gui を上げると、Pi でパネルのビルドに Qt と rviz の開発用パッケージが要るようになる。

ファームは、DM モータのエラーコード 1（イネーブル中 = 正常）を 0 に直して送っている。DM 以外のモータのエラーコードは常に 0。

### 8.4 rabcl: 車輪 → 車体速度

`OmniDrive` に、`CalcVel` の逆向きを足す。

```cpp
// 4 輪の角速度 [rad/s] から、車体の速度（vx, vy [m/s]、wz [rad/s]）を最小二乗で出す。CalcVel の逆
void CalcBodyVel(
  double front_right, double front_left, double back_right, double back_left,
  double & vel_x, double & vel_y, double & vel_z) const;
```

- gtest: `CalcVel` に通した (vx, vy, wz) が `CalcBodyVel` で元に戻る（前進、横、旋回、合成）。4 輪が矛盾する入力（1 輪だけ回る）でも有限の値を返す。
- 機体の値（`WHEEL_SIGN`、ファームの `CHASSIS_ROT_SIGN`、車輪径）は入れない。符号は焼き込みの側で、偽ファームのパラメータ（`wheel.sign` と、8.5 で足す `chassis.rot_sign`）から掛ける。同じ値を焼き込み専用のパラメータとして二重に持たない。

### 8.5 rabbits_sim

- `GammaModel` と、パラメータから `GammaConfig` を作る処理を、ほかのパッケージから使えるライブラリとして公開する（`ament_export_targets`、ヘッダのインストール）。いまの `rabbits_sim_lib` は STATIC で公開しておらず、擬似端末（`pty_link`、`util` が要る）も一緒に入っている。`GammaConfig` を作る処理は `gamma_fake_node.cpp` の中にあるので、ライブラリへ移す。擬似端末を公開するライブラリに含めるかは作る人が決める。
- 偽ファームを実ファームに合わせる。どれも Ref の絵と、再生用 bag の `/reference/motor_commands` が実ファームとずれる原因になる。
  - `config/gamma.yaml` の `spin_speed` を 2.0 → 4.0（別の作業として挙がっているもの。先に済んでいればここではしない）。
  - 旋回の符号 `chassis.rot_sign`（ファームの `CHASSIS_ROT_SIGN`、−1）を足し、`GammaModel` がミキサーに渡す旋回速度に掛ける。
  - 車輪の指令の上限 `wheel.vel_max`（ファームの `WHEEL_VEL_MAX`、24 rad/s）を足し、ファームと同じく、超えるときは並進分だけ縮める。
  - テスト: 旋回の符号で 4 輪の向きが反転する、上限を超える指令で並進だけが縮む。
- `GammaModel` に、IMU の姿勢と首の実角を外から受ける口を足す（例: `SetImu(const rabcl::Attitude & attitude, const rabcl::NeckAngles & neck)` と、IMU が途絶えたことを伝える手段）。受けている間は、実ファーム（gamma_turret_fw の `Controller`）と同じ分岐で、`stabilize` モードが入っていれば `BodyAttitude::UpdateFromImu` で胴体の向きを取り、使い始めに `AnchorImu` でつなぐ。受けていない間は今までどおり `UpdateFromChassisRate`。
  - `gamma_fake_node`（擬似端末で bridge と話す偽ファーム）はこの口を呼ばない。振る舞いは変わらない。
  - 使う部品は rabcl にすでにあるもの（`BodyAttitude`）だけで、新しい変換は書かない。
  - テスト: IMU を渡さなければ今までと同じ結果、渡すと首 Yaw の指令が渡した向きに従う、渡し始めで首が跳ばない、`stabilize` が 0 なら IMU を使わない。

### 8.6 rabbits_description: 単色のモデル

`gamma.xacro` に引数を足し、全リンクを 1 色で描けるようにする（例: `tint:="0.29 0.66 1.0"`。既定は今のまま）。Ref 用の robot_state_publisher だけがこの引数を付けた xacro を使う。メッシュに色が埋まっていて xacro の material で上書きできない場合の方法（単色用のメッシュを別に持つ、など）は作る人が決める。満たすことは「Ref が Cmd / Act と一目で見分けられる」。

### 8.7 rabbits_ws

- jsk_rviz_plugins は、Dev Container のイメージに apt（`ros-jazzy-jsk-rviz-plugins`）で入れる。`.devcontainer/Dockerfile` の apt のパッケージ一覧に足す。通常の apt に入るのを待ち、それまではソースからビルドする段を Dockerfile に持たない（ユーザー決定、2026-12-05。待つ間に、jsk に依存しないノードとパネルを先に作る）。
- テスト用の apt（`ros2-testing`）は Dockerfile に足さない。ほかの ROS パッケージも未検証の版に上がるため。
- `default_package_list.repos` と `ci.repos` には足さない。rabbits_gui の `package.xml` には、通常の apt に入ったあとで `<exec_depend>jsk_rviz_plugins</exec_depend>` を足す（ビルド時の依存にはしない）。
- README に、再生ビューアが jsk_rviz_plugins を使うことと、Dev Container のイメージに入っていることを書く（handbook の ros2-workspace.md のテンプレートに従う）。

## 9. rabbits_gui に足すもの

### 9.1 `motor_plot_node`

`motor_joint_states`（`sensor_msgs/JointState`）と `motor_status`（`rabbits_msgs/MotorStatus`）を購読し、パラメータで渡された関節ごとに次を出す。

| トピック | 型 | 内容 |
|---|---|---|
| `plot/<短い名前>/effort` | `std_msgs/Float32` | effort の絶対値の、直近 `peak_hold` 秒（既定 0.1 秒）の最大値（Yaw は [A]、ほかは [Nm]） |
| `plot/<短い名前>/temperature` | `std_msgs/Float32` | 温度 [℃]。`motor_status` の値をそのまま（絶対値にしない、範囲に収めない、山の保持もしない） |

- 関節名 → 短い名前の対応は `config/gamma.yaml` に置く（`yaw` / `pitch` / `wheel_fr` / `wheel_fl` / `wheel_br` / `wheel_bl` / `leg_fr` / `leg_fl` / `leg_br` / `leg_bl`）。
- メッセージに無い関節は出さない（関節数は復電直後に増減する）。
- 絶対値にするのは、Plotter2D の色が負の値で変わらないため（3 節）。
- 山を `peak_hold` 秒のあいだ出し続ける。Plotter2D は画面を 1 回描くごとに最新の値を 1 つしか取り込まない（毎秒 17〜28 個）ので、100 Hz の値をそのまま出すと、描く間隔より短い山が写らないことがある。持つ状態はこの直近 `peak_hold` 秒ぶんの値だけで、実時間で数える（bag の時刻ではない）。どこへ飛んでも 0.1 秒で入れ替わる。
- gtest: 名前で引く（並びが変わっても同じ）、無い関節は出ない、負の effort が正で出る、山が `peak_hold` 秒のあいだ出続けて、過ぎたら消える。

### 9.2 `status_text_node`

`reference_command` と `game_data_robot` を購読し、10 Hz でテキストを出す。

```
モード: 無限回転 / しゃがみ / リーン 左 / 低速
HP 180 / 200 | 熱量 40 / 90
```

- モードは `reference_command` から読む（キーではなく、機体に渡った指令で判定する。ゲームパッドの bag でも同じに出る）。判定は rabbits_interface が出している値に合わせる: 無限回転は `chassis` モードが 1、低速は `speed` モードが 0（1 が既定の走り）、しゃがみは `body_height` が 0.0（既定は 0.75）、リーンは `body_roll` が負で左、正で右（±0.15 rad）。5 つのモードは毎回のメッセージに全部入っているので、内部状態は要らない。しきい値とモード名は `config/gamma.yaml` に置く。該当なしのときは「通常」。
- 表示は `jsk_rviz_plugin/String`（`std_msgs/String`）を第一候補にする。jsk の独自メッセージに依存しないため。これが 3D ビューへの重ね書きにならない、または複数行や日本語が出ない場合は、`rviz_2d_overlay_plugins`（apt にある。メッセージは `rviz_2d_overlay_msgs/OverlayText`）に替える。jsk の `OverlayText` メッセージは使わない（アンチゴール）。
- gtest: 指令の組み合わせ → 文字列。

### 9.3 再生パネル（rviz のパネル、C++ / Qt）

- 起動時に索引（`replay_index.yaml`）を読む。パスは、launch が rviz2 のノードのパラメータで渡す。索引が無ければパネルは無効の表示にする（ライブで rviz 設定を流用しても落ちない）。
- `/clock` を購読して現在の時刻を出す。表示は始点からの経過（`mm:ss.s`）と全体の長さ。
- ボタン: 頭へ、前の復電、再生 / 一時停止、次の復電、速度（0.1 / 0.25 / 0.5 / 1 / 2 倍）。
- スライダー: 始点〜終点。上に、機体が生きていた区間の帯と、復電の印を描く。ドラッグ中は表示だけ動かし、離したときにシークする。
- プレーヤーの操作は rosbag2 のサービス（`seek` / `toggle_paused` / `set_rate` / `burst`）で行う。サービスが見えないときはボタンを無効にする。
- 再生の時刻が飛んだら（パネルの 1 周期のあいだに 0.5 秒以上戻る、または 2 秒以上進む。自分のシーク、ほかからのシーク、末尾から頭へ戻るループのどれでも）、rviz の中の `jsk_rviz_plugin/TFTrajectory` の表示を一度無効 → 有効にして、線を消す。飛んだ直後に rviz が古い位置で点を 1 つ足すことがあるので、0.3 秒後にもう一度消す。
- 一時停止中にシークしたときは、シークのあと `burst` で 0.1 秒ぶん程度のメッセージを送り、絵をその時刻のものにする。
- 末尾まで再生したあとも、スライダーとボタンで戻れること。`ros2 bag play` は末尾で終わる（3 節）ので、プレーヤーを `--loop` で起動し、終点の少し手前でパネルが一時停止を掛ける。一時停止が間に合わなかったときは頭に戻って再生が続くだけで、壊れない。終点で止まっているときに再生を押したら、頭から再生する。
- 「前 / 次の復電」は、索引にある復電のジャンプ先（7 節の 4）の 1 秒前へ飛ぶ（立ち上がりの前から見るため）。スライダーの上の復電の印も、このジャンプ先に描く。
- Qt に触れないロジック（時刻 ↔ スライダーの位置、前 / 次の復電の選び方、索引の読み込み）は別のクラスにして gtest で検証する。

### 9.4 入力パネル（rviz のパネル、C++ / Qt）

- `game_data_input` を購読し、キー配置の絵を描く。メッセージにある全キー（27 個）とマウスの 5 ボタン。押しているものを塗る。
- マウスの移動量は、直近 0.1 秒の合計を矢印（向きと長さ）で出す。
- 0.5 秒届かなければ全体を薄くする（機体が止まっているのと、入力が無いのを見分ける）。
- 内部状態は「直近 0.1 秒の移動量」だけなので、シークしてもすぐ正しくなる。

### 9.5 rviz 設定と launch

- `rviz/gamma_replay.rviz`: 固定フレーム `odom`。RobotModel × 3（Ref / Cmd / Act）、TFTrajectory（`base_footprint`、`duration` 20 秒）、テキスト、Plotter2D × 20、パネル 2 つ。既存の `rviz/gamma.rviz`（ライブ用）は変えない。
- Plotter2D の設定: `auto scale` は切、`auto color change` 入。
  - 範囲: 下の表の上限を L として、`min value` = L / 4、`max value` = 3L / 4 にする。Plotter2D は設定した範囲の上下に (max − min) / 2 の余白を足して描くので、こうすると枠の下端が 0、上端が L になる。色は、Plotter2D が (値 − min) / (max − min) の 0.3 から混ぜ始めるので、L の 40 % から変わり始め、75 % で真っ赤になる。
  - `Buffer length` は 200。Plotter2D は画面を 1 回描くごとに 1 つ取り込むので、横幅は 10 秒前後になる（描く速さで変わる）。
  - 1 関節につき、トルク / 電流（200 × 110）と、その右隣に温度（108 × 110）を置き、それを 2 列 × 5 行に並べる（左の列が Yaw と車輪 4 つ、右の列が Pitch と脚 4 つ）。テキストはその右。グラフが左を広く使うので、視点（`Focal Point`）をずらして、モデルを右に寄せる。
  - 温度の範囲は、枠の下端が 20 ℃、上端が 80 ℃（`min value` 35、`max value` 65）。同じ決まりで、44 ℃ から色が変わり始め、65 ℃ で真っ赤になる。
  - 線の色は緑（`60; 255; 60`）、上限の色は赤。水色だと、赤との中間が灰色になって黒地で読みにくい。

| グラフ | 上限 | 根拠 |
|---|---|---|
| Yaw [A] | 8.0 | ファームの上限 |
| Pitch [Nm] | 0.5 | 仮。ファームに上限が無い。実際の値は 0.1 Nm 前後 |
| 車輪 [Nm] | 1.35 | 定格 |
| 脚 [Nm] | 4.0 | `LEG_TORQUE_LIMIT` |
| 温度 [℃] | 80（枠の下端は 20） | `LEG_TEMP_LIMIT`（全モータ共通で使う） |

右後の車輪は温度の表示が 194 ℃ で固定になっている個体なので、そのグラフは常に上限の色になる。表示だけの問題として扱い、ここでは特別扱いしない。

- `launch/gamma_replay_view.launch.py`（rabbits_gui）: 既存の `gamma_rviz.launch.py` を `rviz:=false` で include し、Ref の 1 組（ミキサー + robot_state_publisher、ns = `reference`、`publish_footprint` は入）、`motor_plot_node`、`status_text_node`、rviz2（`gamma_replay.rviz`）を足す。全部に `use_sim_time` を付ける。`gamma_rviz.launch.py` には `use_sim_time` の引数が無いので、include を `SetParameter` で包む（試しではこの形で動いた）。
- `launch/gamma_replay.launch.py`（rabbits_bringup）: 引数 `bag`（元の bag のフォルダ）、`rate`（既定 1.0）、`force_bake`（既定 false）。`replay_bake` を走らせ、終わったらプレーヤー（`--clock 100`、一時停止で開始、`/joint_states` → `/motor_joint_states` のリマップ）と `gamma_replay_view.launch.py` を起動する。焼き込みが失敗したら、そこで全体を止める。

TF の木:

```
odom ──(再生用 bag の /tf)── base_position ──(同)── base_footprint ─┬─ command/base_link ── command/*
                                                                    └─ actual/base_link ── actual/*
```

実装で決めたこと: 視点（Orbit）の `Target Frame` は `base_position`。軌跡（TFTrajectory）は `base_footprint`、20 秒、シアン（`0; 255; 255`）、幅 0.005 m。視点の距離と向き、左のパネル（Displays、Views）を畳むこと、TF の軸を出すことは、ユーザーが rviz で調整して保存した値（2026-12-05）。

### 9.6 `imu_footprint_node`: 巻き戻しのあとの傾き（確認済み、変更なし）

`imu_footprint_node` は、IMU の傾きから首の角度ぶんを差し引くために、メッセージごとに `actual/base_link → actual/imu_link` の TF を引く。引けないときは単位変換で続け、警告は 1 回しか出さない。巻き戻した直後にこの警告が出たので、「首の角度を引かない傾き」で Act の胴体を置き続ける疑いがあった。

実測したところ、巻き戻しの直後の数メッセージだけ引けず、そのあとは元どおり引けていた（3 節）。Act の胴体の傾きは巻き戻す前と一致する。`imu_footprint_node` は変えない。

## 10. 作る順番

どの段も、終わった時点で使える。

| 段 | 内容 | 使えるようになるもの |
|---|---|---|
| 1 | 焼き込み（飛びの除去と索引だけ）、再生の launch、再生パネル | 手元の 2 本の bag を、Cmd / Act の 2 体で、スライダーで行き来して見られる |
| 2 | jsk を Dev Container へ、`motor_plot_node`、`status_text_node`、入力パネル、rviz 設定（グラフ 20 枚。温度は空） | トルク / 電流のグラフ、テキスト、入力 |
| 3 | `MotorStatus`（rabbits_msgs、rabcl_ros2、rabbits_bridge、gamma_record）、Pi への反映 | 次の bag から温度のグラフ |
| 4 | （やめた）rabbits_sim の公開、焼き込みに Ref、単色のモデル、Ref の 1 体 | Ref / Cmd / Act の 3 体。冒頭の注記のとおり、作らない |
| 5 | rabcl の `CalcBodyVel`、焼き込みにオドメトリ、TFTrajectory、固定フレーム `odom` | 床の上の移動と軌跡 |

## 11. 確認のしかた

- 各パッケージで `colcon build` → `colcon test` → `colcon test-result --verbose`（Dev Container の中）。
- 2026-12-03 の bag で、次を見る。
  - 焼き込み: 再生用 bag の長さが約 717 秒、生きていた区間が 1 つで約 165 秒、復電の印が 1 つ。
  - 再生: 生きていた区間の中で、先へ 100 秒、戻って 90 秒、一時停止中に 50 秒先、の順に飛び、どれも 1 秒以内にモデルが動く（固まらない）。
  - 末尾まで再生してから、頭へ戻れる。
  - 始点から 42〜45 秒（生きていた区間の頭から数えて）で、テキストが「無限回転」になり、入力パネルの Space が光る。
  - 巻き戻したあと、軌跡に古い線と直線が残らない。
  - 前進（W）で、軌跡がモデルの前へ伸びる。向きが逆なら符号（8.4）を直す。
  - 無限回転（Space）を何度か使ったあとも、静止しているときの Ref と Cmd の首の向きが揃っている。
- 2026-12-01 の bag（`firmware_reboot` が 3 回）でも、焼き込みと再生が通る。復電のジャンプ先が 3 つあり、それぞれの頭で Ref の脚が初期状態から始まり、軌跡の向きが跳ばない。
- 温度は、Pi に反映したあとの新しい bag で確認する。古い bag では温度のグラフが空のままであること。

## 12. 決まり

- コードは C++。Python は launch だけ。整形は ROS 2 の標準リンターに合わせる。
- 新しいノードとロジックは gtest とセット。Qt のパネルは、描画以外をクラスに分けてテストする。
- README は handbook（ros2-package.md / ros2-workspace.md）のテンプレートの章立てを守る。パッケージの README に、使用機体や機体管理リポジトリへのリンクを書かない。
- 公開リポジトリに、メールアドレス、ユーザー名、ホスト名、ローカルの絶対パスを入れない。
- コミットは、ユーザーが内容を見て承認してから。

## 13. 作る人に任せること

- `replay_bake` の内部の分け方、パラメータ名、索引の YAML の細かい形。
- 単色のモデルの実現方法（8.6）。
- パネルの見た目（色、ボタンの大きさ、キーの絵の寸法）。
- Dockerfile の中で jsk_rviz_plugins だけをビルドする手順の細部（8.7）。
- 公開するライブラリに擬似端末を含めるか（8.5）。
- Plotter2D の 1 枚の大きさと間隔の微調整、Pitch の `max value`。
- `burst` で送るメッセージ数。
