# rabbits_gui

[![CI](https://github.com/rabbits-robotics/rabbits_gui/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_gui/actions/workflows/ci.yml)

操作者が見るための道具。今は gamma の rviz 表示（Command / Actual の 2 体）。将来の GUI もここに置く。

設計書: [docs/superpowers/specs/2026-11-01-rviz-command-actual-design.md](docs/superpowers/specs/2026-11-01-rviz-command-actual-design.md)

用語: **Reference** = PC が出す指令（`reference_command`）、**Command** = マイコンがモータに出している指令（ファームの `MOTOR_COMMAND` → bridge の `motor_commands`）、**Actual** = モータのフィードバック（`JOINT_STATE` → `joint_states`）。ここでは Command と Actual を重ねて表示する（Command は不透明、Actual は半透明）。Reference だけを見るなら rabbits_sim。

```
launch/gamma_rviz.launch.py     2 体の表示一式（ミキサー × 2、robot_state_publisher × 2、imu_footprint_node、rviz2）
rviz/gamma.rviz                 RobotModel を 2 つ（Command / Actual）置いた rviz 設定
config/gamma.yaml               imu_footprint_node の設定
src/imu_footprint_node.cpp      IMU の傾きで Actual の胴体を置くノード
```

## 使い方

普段は bringup から使う（`ros2 launch rabbits_bringup gamma.launch.py rviz:=true` / `gamma_sim.launch.py`。bridge と一緒にこの launch を include する）。単体で起動するなら、`/motor_joint_states`（bridge の `joint_states` をリマップしたもの）、`/motor_commands`、`/imu/data` を外から出したうえで:

```bash
ros2 launch rabbits_gui gamma_rviz.launch.py              # rviz2 も起動
ros2 launch rabbits_gui gamma_rviz.launch.py rviz:=false  # TF と joint_states だけ（画面が無いとき）
```

| 引数 | 既定 | 意味 |
|---|---|---|
| `rviz` | `true` | rviz2 を起動する |
| `rviz_config` | `rviz/gamma.rviz` | rviz2 の設定 |

### トピックと TF

| 向き | 名前 | 型 | 出どころ → 行き先 |
|---|---|---|---|
| 入力 | `/motor_joint_states` | `sensor_msgs/JointState` | bridge の `joint_states`（Actual、モータ角）→ `actual` のミキサー |
| 入力 | `/motor_commands` | `sensor_msgs/JointState` | bridge（Command、`MOTOR_COMMAND`）→ `command` のミキサー |
| 入力 | `/imu/data` | `sensor_msgs/Imu` | bridge → `imu_footprint_node` |
| 内部 | `/command/joint_states`, `/actual/joint_states` | `sensor_msgs/JointState` | ミキサー（脚の派生関節 + 首の 0 埋め）→ `robot_state_publisher` |
| TF | `base_footprint → command/base_link` | | `command` のミキサー（4 輪が同じ平面に接地するとした置き方） |
| TF | `base_footprint → actual/base_link` | | `imu_footprint_node`（IMU の傾き + 最も低い車輪が接地） |
| TF | `command/*`, `actual/*` | | 各 `robot_state_publisher`（`frame_prefix`） |

`base_footprint` は 2 体で共通（地面）。rviz の固定フレームもこれ。どちらの胴体も接地点が z = 0 に乗るように置かれるので、車高を上げると胴体が上がり、傾けば傾いて見える。Command と Actual のずれ（脚のランプの遅れ、IMU で見た実際の傾きと指令の差）がそのまま 2 体のずれになる。

### `imu_footprint_node`

Actual の胴体の置き方 `base_footprint → actual/base_link` を決める。`/actual/joint_states` を受けるたびに、脚 4 本のモータ角から接地点を出し（`rabbits_description` のライブラリ）、胴体の回転は IMU、高さは最も低い車輪が地面に乗る位置にする。IMU の姿勢から TF `actual/base_link → actual/imu_link`（首の角度）を引いて胴体の姿勢にし、yaw は捨てる（footprint は胴体の前を向く）。

| パラメータ | 既定 | 意味 |
|---|---|---|
| `attitude_source` | `auto` | 胴体の傾きの出どころ。`auto`: `/imu/data` が `imu_timeout` 以内なら IMU、無ければ脚の接地平面。`imu` / `legs` で固定 |
| `height_mode` | `lowest_wheel` | 高さの決め方。`lowest_wheel`: 傾けた姿勢で最も低い接地点を z = 0 に。`plane`: 4 輪の平面の高さ（Command と同じ） |
| `imu_timeout` | `0.5` | [s] IMU の途絶判定（`auto` のとき） |
| `leg_joints` | 脚 4 本 | FR, FL, BR, BL の関節名（`linkage.leg_azimuth` の順） |
| `footprint_frame` / `base_frame` / `imu_frame` | `base_footprint` / `actual/base_link` / `actual/imu_link` | TF のフレーム名 |
| `linkage.*` | （必須） | 脚リンクの寸法。rabbits_description の `config/gamma_linkage.yaml` を launch で渡す |

見え方の調整: 実機の IMU の取り付け向きが違えば TF（URDF の `imu_link`）で直す。Actual が地面に沈んで見える／浮いて見えるなら `height_mode` を切り替えて比べる。偽ファームは IMU を出さないので `auto` でも脚の平面になり、Command と同じ置き方になる。IMU が無効な四元数（0, 0, 0, 0）や途絶のときも脚の平面に落ちる（INFO で出どころの切り替わりを 1 回出す）。

### rviz 設定（`rviz/gamma.rviz`）

| 表示名 | Description Topic | TF Prefix | Alpha |
|---|---|---|---|
| Command | `/command/robot_description` | `command` | 1.0 |
| Actual | `/actual/robot_description` | `actual` | 0.5 |

固定フレーム `base_footprint`。TF 表示はオフ（2 体分で見づらいため。必要なら Displays で有効にする）。
