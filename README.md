# rabbits_gui

[![CI](https://github.com/rabbits-robotics/rabbits_gui/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_gui/actions/workflows/ci.yml)

操作者が見るための道具。rviz で、機体への指令（Command）と実際の動き（Actual）を 2 体のモデルで重ねて表示する。
記録した bag を、スライダーで前後に行き来しながら同じ表示で見直すこともできる。

![bag の再生。Command / Actual の 2 体と、下に再生パネル](images/gamma_replay.png)

## 構成

| 置き場 | 内容 |
|---|---|
| `imu_footprint_node` | IMU の傾きで Actual の胴体を置くノード |
| `launch/gamma_rviz.launch.py` | 2 体の表示一式（ミキサー × 2、robot_state_publisher × 2、`imu_footprint_node`、rviz2） |
| `rviz/gamma.rviz` | RobotModel を 2 つ置いた rviz 設定。Command は不透明、Actual は半透明 |
| `config/gamma.yaml` | `imu_footprint_node` の設定 |
| `replay_bake` | 記録した bag から、再生用 bag と索引を作るコマンド |
| `PlaybackPanel` | bag の再生を操作する rviz のパネル（再生 / 一時停止、速度、スライダー、復電へのジャンプ） |
| `launch/gamma_replay_view.launch.py` | bag の再生の表示一式（2 体の表示 + 再生パネルつきの rviz2） |
| `rviz/gamma_replay.rviz` | 再生用の rviz 設定。`gamma.rviz` に再生パネルを足したもの |

## インターフェース

### gamma_rviz.launch.py

| 向き | 名前 | 型 | 内容 |
|---|---|---|---|
| 入力 | `/motor_joint_states` | `sensor_msgs/JointState` | モータのフィードバック（Actual） |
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

| パラメータ | 既定 | 内容 |
|---|---|---|
| `bag` | （必須） | 元の bag のフォルダ |
| `output` | `<bag>.replay` | 再生用 bag のフォルダ |
| `force` | `false` | 再生用 bag が最新でも作り直す |

| 出力 | 内容 |
|---|---|
| 再生用 bag | 元の bag のうち、最後の時計の飛び（メッセージの間隔が 60 秒を超える所）より後のメッセージ。トピック名、時刻、中身、QoS、メッセージの定義は元のまま |
| `replay_index.yaml` | 再生用 bag のフォルダに置く索引。下の表 |

| 索引のキー | 内容 |
|---|---|
| `bake_version` | 焼き込みの版 |
| `source_bag` | 元の bag のフォルダ名 |
| `start_ns` / `end_ns` | 再生用 bag の始点と終点 [ns] |
| `dropped_ns` | 元の bag の先頭から切り落とした長さ [ns] |
| `alive` | 機体が生きていた区間（`joint_states` が 0.5 秒以内の間隔で続いた区間）の始点と終点 |
| `reboot_jumps` | 復電のジャンプ先。`firmware_reboot` ごとに 1 つで、区間の頭から 3 秒以内に出たものは区間の始点にする |

### gamma_replay_view.launch.py

| 向き | 名前 | 型 | 内容 |
|---|---|---|---|
| 入力 | `/clock` | `rosgraph_msgs/Clock` | 再生の時刻。全ノードを sim time で動かす |
| 入力 | `/motor_joint_states`、`/motor_commands`、`/imu/data` | | `gamma_rviz.launch.py` と同じ |
| TF | | | `gamma_rviz.launch.py` と同じ |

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

bag を見直すときは、[rabbits_bringup](https://github.com/rabbits-robotics/rabbits_bringup) の `gamma_replay.launch.py` が、再生用 bag の作成から表示までを 1 行で起動する。手で起動するときは、先に再生用 bag を作り、プレーヤーと表示を起動する。

```bash
ros2 run rabbits_gui replay_bake --ros-args -p bag:=<元の bag のフォルダ>
ros2 bag play <元の bag のフォルダ>.replay --loop --clock 100 --start-paused \
  --remap /joint_states:=/motor_joint_states
ros2 launch rabbits_gui gamma_replay_view.launch.py \
  replay_index:=<元の bag のフォルダ>.replay/replay_index.yaml
```

| 引数 | 既定 | 意味 |
|---|---|---|
| `replay_index` | `""` | 索引のパス |
| `rviz_config` | `rviz/gamma_replay.rviz` | rviz2 の設定 |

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
- プレーヤーは `--loop` を付けて起動する。付けないと bag の末尾でプレーヤーが終わり、パネルから戻れなくなる
- `replay_bake` は元の bag を書き換えない。元の bag のフォルダの中は、出力先にできない
- `replay_bake` が出力先を消して作り直すのは、前に `replay_bake` が作ったものだと分かるとき（索引がある、またはフォルダ名が `.replay` で終わる）で、中身が再生用 bag のファイルだけのとき。それ以外は、何も消さずにエラーで止まる。記録した bag のフォルダを間違えて `output` に渡しても消えない
- `replay_bake` は Ctrl-C で止められる。読んでいる途中なら前の再生用 bag は残り、書いている途中なら次の実行で作り直す
- 再生を始める前と、機体が止まっていた区間では、モデルが白く表示される。その時刻の `joint_states` が無く、TF が出ないため

## 設計方針

- 用語: Reference は上位コントローラが出す指令、Command はファームウェアがモータに出している指令、Actual はモータのフィードバック。ここでは Command と Actual を重ねる
- 2 体は地面（`base_footprint`）を共通にし、どちらも接地点が地面に乗るように置く。脚の追従の遅れや、実際の傾きと指令の差が、そのまま 2 体のずれとして見える
- Actual の胴体の傾きは IMU から取る。IMU が無効なとき、途絶えたときは、脚の接地平面に切り替えて表示を続ける
- 脚の寸法と接地点の計算は rabbits_description のライブラリを使い、表示とファームウェアで食い違わないようにする
- bag の再生は rosbag2 のプレーヤーに任せ、パネルはサービスで操作するだけにする。再生時のノードは「いま届いたメッセージを写すだけ」にして、どこへ飛んでも正しい絵になるようにする
- bag 全体を頭から通さないと決まらないもの（時計の飛びの除去、機体が生きていた区間、復電の位置）は、再生の前に `replay_bake` で済ませる
- パネルの判断（時刻とスライダーの対応、前 / 次の復電、終点での自動停止）とプレーヤーの操作は、Qt に触れないクラスに分けてテストする
- ソースは、何に依存するかで 4 つのフォルダに分ける。`types/`（データの型）、`core/`（rclcpp にも Qt にも触れないロジック）、`node/`（rclcpp に触れるもの）、`panel/`（rviz のパネル）。`core/` は単体でテストでき、ノードとパネルは薄く保てる

設計の経緯は [docs/](./docs/) にある。

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
