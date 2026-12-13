# rabbits_gui

[![CI](https://github.com/rabbits-robotics/rabbits_gui/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_gui/actions/workflows/ci.yml)

操作者が見るための道具。rviz で、機体への指令（Command）と実際の動き（Actual）を 2 体のモデルで重ねて表示する。
記録した bag を、スライダーで前後に行き来しながら同じ表示で見直すこともできる。
動いている機体を、同じ表示でリアルタイムに見ることもできる。

## 構成

| 置き場 | 内容 |
|---|---|
| `imu_footprint_node` | IMU の傾きで Actual の胴体を置くノード |
| `launch/gamma_rviz.launch.py` | 2 体の表示一式（ミキサー × 2、robot_state_publisher × 2、`imu_footprint_node`、rviz2） |
| `rviz/gamma.rviz` | RobotModel を 2 つ置いた rviz 設定。Command は不透明、Actual は半透明 |
| `config/gamma.yaml` | `imu_footprint_node`、`motor_plot_node`、`status_text_node` の設定 |
| `replay_bake` | 記録した bag から、再生用 bag と索引を作るコマンド |
| `PlaybackPanel` | bag の再生を操作する rviz のパネル（再生 / 一時停止、速度、スライダー、復電へのジャンプ） |
| `InputPanel` | 操作者の入力（キーとマウス）を、キー配置の絵で見せる rviz のパネル |
| `motor_plot_node` | グラフ用に、モータごとの effort と温度を 1 本ずつのトピックで出すノード |
| `status_text_node` | モード・HP・熱量のテキストを出すノード |
| `launch/gamma_replay_view.launch.py` | bag の再生の表示一式（2 体の表示、グラフとテキスト用のノード、パネルつきの rviz2） |
| `rviz/gamma_replay.rviz` | 再生用の rviz 設定。`gamma.rviz` に、モータごとのグラフ、テキスト、入力パネル、再生パネル、床の上の軌跡を足したもの。固定フレームは `odom` |
| `launch/gamma_live_view.launch.py` | 動いている機体のリアルタイムの表示一式（2 体の表示、グラフとテキスト用のノード、入力パネルつきの rviz2） |
| `rviz/gamma_live.rviz` | リアルタイム用の rviz 設定。`gamma_replay.rviz` から、再生パネルを外し、入力パネルを左の列へ移して、グラフを縦に伸ばしたもの |
| `odometry_node` | 車輪の実測の速度から、床の上の位置と向きをリアルタイムに出すノード |

## インターフェース

### gamma_rviz.launch.py

| 向き | 名前 | 型 | 内容 |
|---|---|---|---|
| 入力 | `/motor_joint_states` | `sensor_msgs/JointState` | モータのフィードバック（Actual）。引数 `actual_topic` で別のトピックに変えられる |
| 入力 | `/motor_commands` | `sensor_msgs/JointState` | ファームウェアがモータに出している指令（Command） |
| 入力 | `/imu/data` | `sensor_msgs/Imu` | IMU の姿勢 |
| TF | `base_footprint → command/base_link` | | 4 輪が同じ平面に接地するとした置き方 |
| TF | `base_footprint → actual/base_link` | | IMU の傾きで、最も低い車輪が接地する置き方 |
| TF | `command/*` / `actual/*` | | 各モデルのリンク |

### imu_footprint_node

| パラメータ | 既定 | 内容 |
|---|---|---|
| `attitude_source` | `auto` | 胴体の傾きの出どころ。`auto` は IMU が届いていれば IMU、無ければ脚の接地平面。`imu` / `legs` で固定 |
| `height_mode` | `lowest_wheel` | 高さの決め方。`lowest_wheel` は最も低い接地点を地面に置く。`plane` は 4 輪の平面の高さ |
| `imu_timeout` | `0.5` | [s] IMU の途絶判定 |
| `leg_joints` | 脚 4 本 | 前右、前左、後右、後左の関節名 |
| `footprint_frame` / `base_frame` / `imu_frame` | `base_footprint` / `actual/base_link` / `actual/imu_link` | TF のフレーム名 |
| `linkage.*` | （必須） | 脚リンクの寸法。rabbits_description の `config/gamma_linkage.yaml` を渡す |

### replay_bake

記録した bag（元の bag）を読み、再生用 bag と索引を書いて終わる。トピックは持たない。
オドメトリ（車輪の実測の速度から出した、床の上の位置と向き）も、ここで計算して再生用 bag に足す。

| パラメータ | 既定 | 内容 |
|---|---|---|
| `bag` | （必須） | 元の bag のフォルダ |
| `output` | `<bag>.replay` | 再生用 bag のフォルダ |
| `force` | `false` | 再生用 bag が最新でも作り直す |
| `odom` | `true` | オドメトリを足す。`false` なら、下の 2 行のパラメータは要らず、機体を原点に固定する TF を足す |
| `wheel.wheel_d` / `wheel.body_d` / `wheel.sign` / `chassis.rot_sign` | （`odom` が `true` なら必須） | 車輪径 [m]、車輪の接地点の配置径 [m]、車輪の回転向き、旋回の符号。偽ファームの定数（rabbits_sim の `config/gamma.yaml`）と同じ値 |
| `wheel_joints` | （同上） | 車輪 4 つ（右前、左前、右後、左後の順）の関節名。`config/gamma.yaml` を渡す |

| 出力 | 内容 |
|---|---|
| 再生用 bag | 元の bag のうち、最後の時計の飛び（メッセージの間隔が 60 秒を超える所）より後のメッセージ。トピック名、時刻、中身、QoS、メッセージの定義は元のまま |
| `/tf` | 再生用 bag に足すトピック（`tf2_msgs/TFMessage`）。`odom → base_position`（位置だけ）と `base_position → base_footprint`（向きだけ）。`joint_states` 1 つにつき 1 つ、届かない間は最後の位置を 0.1 秒ごと。`odom` が `false` なら、原点を 0.1 秒ごと |
| `replay_index.yaml` | 再生用 bag のフォルダに置く索引。下の表 |

| 索引のキー | 内容 |
|---|---|
| `bake_version` | 焼き込みの版 |
| `source_bag` | 元の bag のフォルダ名 |
| `start_ns` / `end_ns` | 再生用 bag の始点と終点 [ns] |
| `dropped_ns` | 元の bag の先頭から切り落とした長さ [ns] |
| `alive` | 機体が生きていた区間（`joint_states` が 0.5 秒以内の間隔で続いた区間）の始点と終点 |
| `reboot_jumps` | 復電のジャンプ先。`firmware_reboot` ごとに 1 つで、区間の頭から 3 秒以内に出たものは区間の始点にする |
| `params_hash` | 焼き込みに使ったパラメータのハッシュ。変わっていたら作り直す |

### gamma_replay_view.launch.py

| 向き | 名前 | 型 | 内容 |
|---|---|---|---|
| 入力 | `/clock` | `rosgraph_msgs/Clock` | 再生の時刻。全ノードを sim time で動かす |
| 入力 | `/motor_joint_states`、`/motor_commands`、`/imu/data` | | `gamma_rviz.launch.py` と同じ |
| 入力 | `/tf`（`odom → base_position → base_footprint`） | `tf2_msgs/TFMessage` | 床の上の位置と向き。再生用 bag に `replay_bake` が入れたもの。無ければ、モデルは表示されない（固定フレームが `odom` のため） |
| 入力 | `/motor_status` | | `motor_plot_node` と同じ |
| 入力 | `/reference_command`、`/game_data_robot` | | `status_text_node` と同じ |
| 入力 | `/game_data_input` | | `InputPanel` と同じ |
| 出力 | `/plot/<短い名前>/effort`、`/plot/<短い名前>/temperature` | | `motor_plot_node` と同じ |
| 出力 | `/status_text` | | `status_text_node` と同じ |
| TF | | | `gamma_rviz.launch.py` と同じ |

### gamma_live_view.launch.py

| 向き | 名前 | 型 | 内容 |
|---|---|---|---|
| 入力 | `/joint_states` | `sensor_msgs/JointState` | モータのフィードバック（Actual）。機体の bridge が出している名前のまま受ける |
| 入力 | `/motor_commands`、`/imu/data` | | `gamma_rviz.launch.py` と同じ |
| 入力 | `/motor_status` | | `motor_plot_node` と同じ |
| 入力 | `/reference_command`、`/game_data_robot` | | `status_text_node` と同じ |
| 入力 | `/game_data_input` | | `InputPanel` と同じ |
| 出力 | `/plot/<短い名前>/effort`、`/plot/<短い名前>/temperature` | | `motor_plot_node` と同じ |
| 出力 | `/status_text` | | `status_text_node` と同じ |
| TF | `odom → base_position → base_footprint` | | 原点に固定（static）。`fixed_origin:=false` なら出さない（`odometry_node` などが外から出す） |
| TF | | | ほかは `gamma_rviz.launch.py` と同じ |

機体が購読しているトピック（`/reference_command`、`/game_data_input` など）は出さない。

### odometry_node

| 向き | 名前 | 型 | 内容 |
|---|---|---|---|
| 入力 | `joint_states` | `sensor_msgs/JointState` | モータのフィードバック。車輪 4 つの velocity を名前で引く |
| TF | `odom → base_position` | | 床の上の位置（向きなし）。`joint_states` を受けるたびに出す。時刻は `joint_states` のまま |
| TF | `base_position → base_footprint` | | 床の上の向き（ヨーだけ） |

| パラメータ | 既定 | 内容 |
|---|---|---|
| `wheel.wheel_d` / `wheel.body_d` / `wheel.sign` / `chassis.rot_sign` | （必須） | 車輪径 [m]、車輪の接地点の配置径 [m]、車輪の回転向き、旋回の符号。`replay_bake` と同じ |
| `wheel_joints` | （必須） | 車輪 4 つ（右前、左前、右後、左後の順）の関節名。`config/gamma.yaml` を渡す |
| `wheel_velocity_offset` | `0.0` | [rad/s] 車輪の velocity に足す補正。フィードバックの量子化の切り捨てを打ち消す |
| `odom_frame` / `position_frame` / `footprint_frame` | `odom` / `base_position` / `base_footprint` | TF のフレーム名 |

### PlaybackPanel

rviz2 のノードの上で動く。

| 向き | 名前 | 型 | 内容 |
|---|---|---|---|
| 呼び出し | `/rosbag2_player/seek` | `rosbag2_interfaces/srv/Seek` | スライダー、頭へ、前 / 次の復電 |
| 呼び出し | `/rosbag2_player/pause`、`/rosbag2_player/resume` | `rosbag2_interfaces/srv/Pause`、`Resume` | 再生 / 一時停止。終点の手前での自動停止 |
| 呼び出し | `/rosbag2_player/set_rate` | `rosbag2_interfaces/srv/SetRate` | 速度 |
| 呼び出し | `/rosbag2_player/burst` | `rosbag2_interfaces/srv/Burst` | 一時停止中のシークのあと、絵を更新するために 60 メッセージだけ送らせる |
| 呼び出し | `/rosbag2_player/is_paused`、`/rosbag2_player/get_rate` | `rosbag2_interfaces/srv/IsPaused`、`GetRate` | 状態の問い合わせ（0.5 秒ごと） |

| パラメータ | 既定 | 内容 |
|---|---|---|
| `replay_index` | `""` | 索引（`replay_index.yaml`）のパス。rviz2 のノードのパラメータとして渡す。読めなければパネルは無効になる |

### motor_plot_node

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 入力 | `motor_joint_states` | `sensor_msgs/JointState` | モータのフィードバック |
| 入力 | `motor_status` | `rabbits_msgs/MotorStatus` | モータの温度 |
| 出力 | `plot/<短い名前>/effort` | `std_msgs/Float32` | effort の絶対値の、直近 `peak_hold` 秒の最大値。入力を受けるたびに出す。入力に無い関節の分は出さない |
| 出力 | `plot/<短い名前>/temperature` | `std_msgs/Float32` | 温度 [℃]。受けた値をそのまま、入力を受けるたびに出す。入力に無い関節の分は出さない |

| パラメータ | 既定 | 内容 |
|---|---|---|
| `joints` | （必須） | 関節名の並び |
| `short_names` | （必須） | トピック名に使う短い名前の並び。`joints` と同じ長さ |
| `peak_hold` | `0.1` | [s] 山を出し続ける長さ（実時間）。`0` なら絶対値をそのまま出す |

### status_text_node

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 入力 | `reference_command` | `rabbits_msgs/ReferenceCommand` | 機体への指令。モードを読む |
| 入力 | `game_data_robot` | `rabbits_msgs/GameDataRobot` | HP と熱量 |
| 出力 | `status_text` | `std_msgs/String` | 2 行のテキスト（1 行目がモード、2 行目が HP と熱量）。10 Hz |

| パラメータ | 既定 | 内容 |
|---|---|---|
| `chassis_mode` / `spin_value` | `chassis` / `1` | このモードがこの値なら「無限回転」 |
| `speed_mode` / `slow_value` | `speed` / `0` | このモードがこの値なら「低速」 |
| `crouch_height` | `0.3` | `body_height` がこれ未満なら「しゃがみ」 |
| `lean_roll` | `0.05` | [rad] `body_roll` の大きさがこれを超えたら「リーン」。負が左、正が右 |
| `timeout` | `1.0` | [s] これ以上届かなければ `--` にする |

### InputPanel

rviz2 のノードの上で動く。

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 入力 | `game_data_input` | `rabbits_msgs/GameDataInput` | キーとマウス |

## 使い方

普段は [rabbits_bringup](https://github.com/rabbits-robotics/rabbits_bringup) の launch から使う。単体で起動するときは、入力の 3 トピックを外から出したうえで起動する。

```bash
ros2 launch rabbits_gui gamma_rviz.launch.py              # rviz2 も起動
ros2 launch rabbits_gui gamma_rviz.launch.py rviz:=false  # TF と joint_states だけ
```

| 引数 | 既定 | 意味 |
|---|---|---|
| `rviz` | `true` | rviz2 を起動する |
| `rviz_config` | `rviz/gamma.rviz` | rviz2 の設定 |
| `actual_topic` | `/motor_joint_states` | Actual にするモータのフィードバックのトピック |

動いている機体をリアルタイムに見るときは、機体と同じネットワークにつないだ PC で、機体と同じ `ROS_DOMAIN_ID` を付けて起動する。機体の側は、普段どおり起動しておく（rviz なし）。[rabbits_bringup](https://github.com/rabbits-robotics/rabbits_bringup) の `gamma_live.launch.py` が、床の上の位置（`odometry_node`）と表示を 1 行で起動する。単体で起動すると、モデルは原点に置いたままで、床の上は動かない。

```bash
ROS_DOMAIN_ID=<機体のドメイン ID> ros2 launch rabbits_bringup gamma_live.launch.py      # 床の上の位置と軌跡つき
ROS_DOMAIN_ID=<機体のドメイン ID> ros2 launch rabbits_gui gamma_live_view.launch.py     # モデルは原点に固定
```

| 引数 | 既定 | 意味 |
|---|---|---|
| `rviz_config` | `rviz/gamma_live.rviz` | rviz2 の設定 |
| `fixed_origin` | `true` | モデルを原点に固定する。`false` なら、`odom → base_position → base_footprint` の TF を外から出す |

画面に出るものは bag の再生と同じで、再生パネルが無い。入力パネルは左の列（Displays の下）にあり、グラフは 3D ビューの高さいっぱいに並ぶ。配置は、幅 1920、高さ 1080 の画面でウィンドウを最大にしたときに合わせてある。床の上の原点と向き 0 は、起動して最初に機体の `joint_states` が届いた所で、置き直すときは起動し直す。

機体なしで試すときは、記録した bag を、機体に届かないドメインで流す。

```bash
export ROS_DOMAIN_ID=<機体と違うドメイン ID> ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # 2 つの端末の両方で
ros2 bag play <元の bag のフォルダ>
ros2 launch rabbits_bringup gamma_live.launch.py
```

bag を見直すときは、[rabbits_bringup](https://github.com/rabbits-robotics/rabbits_bringup) の `gamma_replay.launch.py` が、再生用 bag の作成から表示までを 1 行で起動する。手で起動するときは、先に再生用 bag を作り、プレーヤーと表示を起動する。手で作るときは、`odom:=false` を付けてオドメトリなしにする。この場合、機体は床の上を動かず、原点に固定で表示される（オドメトリつきは、定数を渡してくれる rabbits_bringup の launch で作る）。

```bash
ros2 run rabbits_gui replay_bake --ros-args -p bag:=<元の bag のフォルダ> -p odom:=false
ros2 bag play <元の bag のフォルダ>.replay --loop --clock 100 --start-paused \
  --remap /joint_states:=/motor_joint_states
ros2 launch rabbits_gui gamma_replay_view.launch.py \
  replay_index:=<元の bag のフォルダ>.replay/replay_index.yaml
```

| 引数 | 既定 | 意味 |
|---|---|---|
| `replay_index` | `""` | 索引のパス |
| `rviz_config` | `rviz/gamma_replay.rviz` | rviz2 の設定 |

![bag の再生。Command / Actual の 2 体、左にモータごとのグラフ、上にモードと HP、下に入力パネルと再生パネル](images/gamma_replay.png)

画面の見方:

| 場所 | 内容 |
|---|---|
| 3D ビュー | Command（不透明）と Actual（半透明）の 2 体。床の格子の上を、機体が動いたとおりに動く。画面は機体の位置を追い、機体が回っても画面は回らない |
| シアンの線 | 直近 20 秒に機体の中心が通った跡（軌跡）。シークすると消えて、そこから引き直す |
| 赤・緑・青の短い軸 | TF の各フレームの向き（x、y、z）。Displays の「TF」のチェックで消せる |
| 3D ビューの左 | モータごとのグラフ。トルク / 電流と、その右隣に温度。左の 2 枚が Yaw と車輪、右の 2 枚が Pitch と脚。横幅は直近の 10 秒前後 |
| トルク / 電流のグラフ | 枠の下端が 0、上端が上限（Yaw 8 A、Pitch 0.5 Nm、車輪 1.35 Nm、脚 4.0 Nm）。上限の 40 % から色が緑から赤へ変わり始め、75 % 以上で真っ赤になる |
| 温度のグラフ | 枠の下端が 20 ℃、上端が 80 ℃。44 ℃ から色が変わり始め、65 ℃ 以上で真っ赤になる |
| 3D ビューの上 | モード（無限回転 / しゃがみ / リーン 左・右 / 低速。どれでもなければ通常）、HP、熱量 |
| 下の左 | 入力パネル。押しているキーとマウスのボタンが青くなる。黄色の矢印はマウスの移動量 |
| 下の右 | 再生パネル |

再生パネルの操作:

| 操作 | 動き |
|---|---|
| 再生 / 一時停止 | 一時停止で始まる。終点の手前で自動で止まり、そこで再生を押すと頭から再生する |
| スライダー | ドラッグ中は時刻の表示だけが動き、離した所へ飛ぶ。緑の帯は機体が生きていた区間、赤い印は復電 |
| ◀ 復電 / 復電 ▶ | 前 / 次の復電の 1 秒前へ飛ぶ。飛んでから 2 秒以内に ◀ を押すと、もう 1 つ前へ飛ぶ |
| 頭へ | 始点へ飛ぶ |
| 速度 | 0.1 / 0.25 / 0.5 / 1 / 2 倍 |

## ビルド・テスト

```bash
colcon build --packages-up-to rabbits_gui
colcon test --packages-select rabbits_gui
colcon test-result --verbose
```

## 運用上の注意

- Actual が地面に沈んで見える、浮いて見えるときは、`height_mode` を切り替えて比べる
- IMU の取り付け向きが違って見えるときは、URDF の `imu_link` で直す
- 偽ファームは IMU を出さない。Actual は脚の接地平面で置かれ、Command と同じ置き方になる
- rviz の TF 表示はオフにしてある。2 体分が重なって見づらいため
- bag の再生は、全ノードを sim time で動かす。sim time でないと、巻き戻したときに関節の TF が出なくなり、モデルが固まる
- グラフとテキストの表示は jsk_rviz_plugins（Plotter2D、String）を使う。入っていない環境では、rviz2 は動き、モデルと 2 つのパネルも使えるが、グラフとテキストだけが出ない（Displays にエラーの印が付く）
- グラフのトルク / 電流は絶対値で、向きは分からない。グラフに出る数値は線に重なって描かれる
- グラフの線と数値は、直近 0.1 秒の最大値。rviz のグラフは画面を 1 回描くごとに値を 1 つしか取り込まないので、短い山を取りこぼさないように、山を 0.1 秒のあいだ出し続けている。山は実際より 0.1 秒ほど長く見える
- グラフの横幅（時間）は、rviz が画面を描く速さで変わる。毎秒 20〜27 回なら 7〜10 秒
- パネルとテキストは日本語を出す。日本語のフォントが無い環境では、文字が □ になる
- `motor_status` が入っていない古い bag では、温度のグラフは出ない（枠も出ず、トルク / 電流の右隣が空く）
- 値が範囲を超えると、線は枠の上で切れる。値は、グラフに出る数値で読む
- 入力パネルと HP・熱量は、bag の時刻で 0.5 秒 / 1 秒届かなければ、薄くなる / `--` になる。再生を一時停止している間は、止めた時点の内容を出したままにする
- プレーヤーは `--loop` を付けて起動する。付けないと bag の末尾でプレーヤーが終わり、パネルから戻れなくなる
- `replay_bake` は元の bag を書き換えない。元の bag のフォルダの中は、出力先にできない
- `replay_bake` が出力先を消して作り直すのは、前に `replay_bake` が作ったものだと分かるとき（索引がある、またはフォルダ名が `.replay` で終わる）で、中身が再生用 bag のファイルだけのとき。それ以外は、何も消さずにエラーで止まる。記録した bag のフォルダを間違えて `output` に渡しても消えない
- `replay_bake` は Ctrl-C で止められる。読んでいる途中なら前の再生用 bag は残り、書いている途中なら次の実行で作り直す
- `replay_bake` は、前に作った再生用 bag が最新なら何もしない。焼き込みの版、元の bag の名前、パラメータのどれかが変わっていれば、自動で作り直す。オドメトリの計算の決まりを変えるときは、焼き込みの版（`ReplayIndex::BAKE_VERSION`）を上げる
- 再生を始める前と、機体が止まっていた区間では、モデルが白く表示される。その時刻の `joint_states` が無く、TF が出ないため
- 床の上の位置と向きは、車輪の実測の速度だけから計算した参考の値（IMU は使わない）。車輪の滑りは入らないので、長く走るほど、また無限回転を使うほど、実際の位置と向きからずれる。機体が止まっていた区間では、最後の位置に出る。始点は、再生用 bag の頭で原点、向き 0
- 機体と同じ `ROS_DOMAIN_ID` で `ros2 bag play` をしない。bag には機体への指令（`/reference_command`、`/game_data_input`）が入っていて、機体の bridge がそれを受けて動く。機体の記録にも混ざる。機体の `ROS_DOMAIN_ID` は `export` せず、リアルタイムの表示のコマンドにだけ付ける
- リアルタイムの表示には、機体の上位コントローラと PC の間で、DDS の UDP が両方向に通ることが要る。機体の側のファイアウォールが PC からの UDP を落としていると、PC からトピックの一覧も見えない
- リアルタイムの表示では、TF の時刻は機体の時計のまま出す。PC と機体の時計がずれていても、モデルは出る
- リアルタイムの床の上の位置は、機体の電源が切れている間は出ない（モデルも出ない）。電源が戻ると、止まる前の位置から続ける
- gamma の車輪のモータは、止まっていても velocity が 4 輪とも −0.0488 rad/s になる（速度のフィードバックが 12 ビットの切り捨てのため）。そのまま積分すると、向きが毎秒 0.64 度ずつ回る。`odometry_node` は `wheel_velocity_offset`（`config/gamma.yaml`）で打ち消している。`replay_bake` には、この補正をまだ入れていない
- 軌跡の線は、rviz の表示（jsk の TFTrajectory）が再生中にためている。再生パネルが、時刻が飛んだとき（シーク、末尾から頭へ戻ったとき）に線を消す。再生パネルを閉じていると、飛んだあとに古い線と直線が残る

## 設計方針

- 用語: Reference は上位コントローラが出す指令、Command はファームウェアがモータに出している指令、Actual はモータのフィードバック。ここでは Command と Actual を重ねる
- 2 体は地面（`base_footprint`）を共通にし、どちらも接地点が地面に乗るように置く。脚の追従の遅れや、実際の傾きと指令の差が、そのまま 2 体のずれとして見える
- Actual の胴体の傾きは IMU から取る。IMU が無効なとき、途絶えたときは、脚の接地平面に切り替えて表示を続ける
- 脚の寸法と接地点の計算は rabbits_description のライブラリを使い、表示とファームウェアで食い違わないようにする
- bag の再生は rosbag2 のプレーヤーに任せ、パネルはサービスで操作するだけにする。再生時のノードは「いま届いたメッセージを写すだけ」にして、どこへ飛んでも正しい絵になるようにする
- bag 全体を頭から通さないと決まらないもの（時計の飛びの除去、機体が生きていた区間、復電の位置）は、再生の前に `replay_bake` で済ませる
- パネルの判断（時刻とスライダーの対応、前 / 次の復電、終点での自動停止）とプレーヤーの操作は、Qt に触れないクラスに分けてテストする
- グラフとテキストは、値を `std_msgs` の型で出す小さなノードと、rviz の既製の表示（jsk_rviz_plugins）に分ける。このパッケージは jsk_rviz_plugins にビルド時に依存せず、rviz の設定から実行時に使うだけにする
- モードは、キーではなく機体に渡った指令（`reference_command`）から読む。ゲームパッドで操作した bag でも同じに出る
- ソースは、何に依存するかで 4 つのフォルダに分ける。`types/`（データの型）、`core/`（rclcpp にも Qt にも触れないロジック）、`node/`（rclcpp に触れるもの）、`panel/`（rviz のパネル）。`core/` は単体でテストでき、ノードとパネルは薄く保てる

設計の経緯は [docs/](./docs/) にある。

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
