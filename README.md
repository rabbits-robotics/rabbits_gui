# rabbits_gui

[![CI](https://github.com/rabbits-robotics/rabbits_gui/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_gui/actions/workflows/ci.yml)

操作者が見るための道具。rviz で、機体への指令（Command）と実際の動き（Actual）を 2 体のモデルで重ねて表示する。

## 構成

| 置き場 | 内容 |
|---|---|
| `imu_footprint_node` | IMU の傾きで Actual の胴体を置くノード |
| `launch/gamma_rviz.launch.py` | 2 体の表示一式（ミキサー × 2、robot_state_publisher × 2、`imu_footprint_node`、rviz2） |
| `rviz/gamma.rviz` | RobotModel を 2 つ置いた rviz 設定。Command は不透明、Actual は半透明 |
| `config/gamma.yaml` | `imu_footprint_node` の設定 |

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

## 設計方針

- 用語: Reference は上位コントローラが出す指令、Command はファームウェアがモータに出している指令、Actual はモータのフィードバック。ここでは Command と Actual を重ねる
- 2 体は地面（`base_footprint`）を共通にし、どちらも接地点が地面に乗るように置く。脚の追従の遅れや、実際の傾きと指令の差が、そのまま 2 体のずれとして見える
- Actual の胴体の傾きは IMU から取る。IMU が無効なとき、途絶えたときは、脚の接地平面に切り替えて表示を続ける
- 脚の寸法と接地点の計算は rabbits_description のライブラリを使い、表示とファームウェアで食い違わないようにする

設計の経緯は [docs/](./docs/) にある。

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
