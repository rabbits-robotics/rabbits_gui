# gamma 実機の rviz 表示（Command / Actual の 2 体 + IMU の傾き）設計

2026-11-01。対象リポジトリ: rabcl（上りメッセージ追加）、rabcl_ros2（変換追加）、rabbits_bridge（発行追加）、gamma_turret_fw（送信追加）、rabbits_sim（偽ファームの送信追加、yaml 読み込みの置き換え）、rabbits_description（yaml 読み込みと接地点の計算をライブラリ化）、rabbits_gui（新規）、rabbits_bringup（launch の差し替え）、rabbits_ws（repos）。

## 0. 用語

| 名前 | 何か | どこにあるか |
|---|---|---|
| **Reference** | PC が作る指令（車高・ロール・ピッチ、視点の向き、車体速度） | `reference_command`（rabbits_interface → robot_bridge） |
| **Command** | マイコンが Reference を変換して **各モータに出している指令**（脚: ランプ後の目標角、首 Yaw: Gimbal を通した関節角の目標、車輪: 目標角速度） | ファームの中（今回これを PC に返す） |
| **Actual** | モータのフィードバック（JOINT_STATE）と IMU | ファーム → `joint_states` / `imu/data` |

今回は **Command と Actual** を rviz で重ねて見る。Reference のモデルを同時に出すのは後回し（偽ファーム単体で Reference を見る機能は rabbits_sim にある）。

## 1. 目的

実機の gamma を動かしながら、マイコンがモータに出している指令（Command）とモータの実際の姿勢（Actual）を rviz に 2 体のロボットモデルとして重ねて表示し、ずれを目で拾えるようにする。拾いたいずれは 2 種類。

- 脚の追従誤差: 指令角に対して実角が遅れる、届かない（2026-11-01 の脚試験で左後脚が約 2 倍の摩擦で遅れ・残差 0.06〜0.10 rad）。
- 胴体の傾きと脚姿勢の不整合: 脚は指令どおりなのに胴体が傾いている（脚が浮いている、地面が平らでない）。胴体の傾きは IMU（BNO055）から取る。

背景: 2026-11-01 に実機で PC リンクと脚の動作が通り、ファームから JOINT_STATE（100 Hz）と IMU（100 Hz）が robot_bridge 経由で届いている。rviz では Actual の 1 体しか見られず、胴体は「4 輪とも接地している」前提の置き方なので IMU の情報が絵に出ていない。また「指令」を PC 側で BodyPosture から再計算して出す案は、ファームが Solve に渡す首の実角や Gimbal の胴体ヨー補正を PC が持っていないため、式がファームとずれる（レビューで判明）。Command をファームから返してもらえば PC 側に変換は要らず、ファームと偽ファームの違いも起きない。

## 2. ゴール・非ゴール・アンチゴール

ゴール:

- ファームが上りの新メッセージ **`MOTOR_COMMAND`**（100 Hz）で、そのティックにモータへ送った指令を返す。bridge はそれを機体を知らずに `sensor_msgs/JointState` の `motor_commands` に写す。
- rviz に同じ URDF のモデルを 2 体表示する。Command は不透明、Actual は半透明（Alpha 0.5）。どちらも全関節（モータ関節 + 脚の派生関節）が動く。
- Actual の胴体の傾きは IMU のロール・ピッチで決め、ヨーは使わない（Command と重ねて見るため）。IMU が首の先（`imu_link`）にあっても、首の角度ぶんを TF で差し引いて胴体の傾きにする。
- Actual の高さは「いちばん低い車輪の接地点が地面 z = 0 に乗る」で決める。見え方を見て調整する前提で、パラメータで切り替えられる。
- 偽ファーム（`gamma_sim.launch.py`）も `MOTOR_COMMAND` を返し、同じ構成で 2 体表示できる。IMU が無い環境では Actual の胴体が今までどおりの置き方（4 輪接地の平面）に自動で落ちる。
- 新パッケージ rabbits_gui は「操作者が見るための道具」の置き場所。今回は rviz 向けの補助ノードと rviz 設定だけだが、将来の rqt プラグインや独自画面もここに入れる。
- 実装は C++（launch のみ `.launch.py`）。ロジックは gtest で検証し、CI を回す（README 2 行目にバッジ）。ファームは実機で `MOTOR_COMMAND` が届くのを確認してからコミットする。

非ゴール（今回やらない）:

- Reference のモデルの同時表示（後回し）。
- オドメトリ、床の上の移動、物理シミュレーション。
- Command と Actual の差分を数値で出す（別トピック、グラフ、色分け）。
- ランプ前の目標値を返す（Command はランプ後。必要になれば別メッセージで足す）。
- `imu_link` の正確な位置・向きの確定（首が付いたあとに URDF 側で直す。本設計は TF から取るので URDF が直れば追従する）。

アンチゴール（これが起きたら失敗）:

- PC 側に「Reference → 関節角」の変換を持つ（ファームと式がずれる温床。今回の設計変更の理由）。
- rabbits_bridge に機体固有のコードや分岐が入る。`MOTOR_COMMAND` の変換は `JOINT_STATE` と同じく関節番号 → 名前の写しだけ。
- rabcl に機体の値が入る。rabbits_description が `rabbits_msgs` に依存する。rabcl_ros2 が rclcpp に依存し始める。
- gamma_linkage.yaml を rabcl の設定構造体に詰め替えるコードが 3 か所に増える（今は description のミキサーと sim の 2 か所。今回 1 か所にまとめ、gui の IMU ノードもそれを使う）。

## 3. 構成

```
[gamepad_node など]  rabbits_interface
        │ /reference_command
        ▼
[robot_bridge]  rabbits_bridge（実機: /dev/ttyUSB*、偽ファーム: pty）
        │ ↑ MOTOR_COMMAND（新）→ /motor_commands（sensor_msgs/JointState）
        │ ↑ JOINT_STATE → /motor_joint_states（joint_states をリマップ、今と同じ）
        │ ↑ IMU → /imu/data
        ├──────────────────────────────┐
        ▼                              ▼
[linkage_state_publisher]       [linkage_state_publisher]       rabbits_description（ミキサー）
 ns=command                      ns=actual
 motor_joint_states ← /motor_commands   motor_joint_states ← /motor_joint_states
 publish_footprint=true          publish_footprint=false
 base_frame=command/base_link    base_frame=actual/base_link
        │ /command/joint_states         │ /actual/joint_states
        │ TF base_footprint → command/base_link（4 輪接地の平面）
        ▼                              ▼
[robot_state_publisher]         [robot_state_publisher]
 ns=command, frame_prefix=command/   ns=actual, frame_prefix=actual/
        │ TF command/*                  │ TF actual/*（actual/imu_link を含む）
        │                              ▼
        │                       [imu_footprint_node]  rabbits_gui
        │                        /imu/data + /actual/joint_states + TF(actual/base_link → actual/imu_link)
        │                        TF base_footprint → actual/base_link（IMU のロール・ピッチ、最低車輪を z = 0 に）
        ▼                              ▼
[rviz2]  固定フレーム base_footprint、RobotModel × 2（/command/robot_description, /actual/robot_description）
```

- `/joint_states` という名前のトピックは使わない（`command/joint_states` と `actual/joint_states`）。1 トピック 1 発行元は守る。
- 2 つの `robot_state_publisher` は同じ xacro から同じ `robot_description` を作り、`frame_prefix` でフレーム名だけ分ける。`base_footprint` は接頭辞なしで共通にし、2 体が同じ原点に重なる。
- Command 側の胴体は今のミキサーの平面の置き方のまま（Command は全脚が指令どおり接地している前提の絵でよい）。

## 4. プロトコル（rabcl）: 上り `MOTOR_COMMAND`

`docs/superpowers/specs/2026-10-22-robot-protocol-design.md` の上り表に追加する。

| type | 名前 | payload | 周期 |
|---|---|---|---|
| 0x05 | `MOTOR_COMMAND` | `count u8` + count × { `id u8`, `position f32 [rad]`, `velocity f32 [rad/s]`, `effort f32 [Nm または A]` } | 制御周期ごと（gamma 100 Hz）。そのティックにモータへ指令を送った関節だけ |

- 1 関節 13 B、最大 19 関節（1 + 19 × 13 = 248 B）。`MAX_MOTOR_COMMANDS = 19`。
- 意味: 位置制御の関節（脚、首 Yaw）は `position` = 目標角（ランプ後）、`velocity` = 0。速度制御の関節（車輪）は `velocity` = 目標角速度、`position` = 0。`effort` はフィードフォワードのトルク（脚の `tff`、首 Yaw の出力トルク）。何を入れるかは機体のファームが決める（rabcl は意味を決めない）。
- 名前を `JOINT_COMMAND` にしなかったのは、下りの `JOINT_CMD`（0x82、PC → ファームの関節指令）と紛らわしいため。「モータへの指令」で `MOTOR_COMMAND`。
- 実装: `protocol.hpp` に `struct MotorCommand { uint8_t id; float position, velocity, effort; }`、`MOTOR_COMMAND_ITEM_LEN = 13`、`EncodeMotorCommand(const MotorCommand *, uint8_t count, uint8_t * buf, size_t cap)`、`DecodeMotorCommand(const uint8_t * payload, size_t len, MotorCommand * out, uint8_t cap, uint8_t & count)`。`JointState` と同じ形。
- テスト（gtest）: 往復で一致、`count` 超過と `len` 不整合で false、空（count 0）の往復。
- 通信量: 11 関節で 5 + 1 + 143 = 149 B/周期 → 100 Hz で 14.9 kB/s。`JOINT_STATE`（11 関節 204 B）+ `IMU`（41 B）と合わせて約 40 kB/s、921600 bps（約 92 kB/s）の 43 %。

## 5. rabcl_ros2

`Convert::MotorCommandsToMsg(const rabcl::protocol::MotorCommand * cmds, uint8_t count, const std::vector<std::string> & names, sensor_msgs::msg::JointState & msg)`。`JointStatesToMsg` と同じ: 名前は番号から引き、知らない番号は飛ばして false。`position` / `velocity` / `effort` を写す。テストは `JointStatesToMsg` のものに倣う（既知の番号、未知の番号、空）。

## 6. rabbits_bridge

`robot_bridge_node`: `MOTOR_COMMAND` を受けたら `MotorCommandsToMsg` で `motor_commands`（`sensor_msgs/JointState`、`header.stamp` = 受信時刻）に発行する。`JOINT_STATE` の分岐のコピーで、未知の関節番号の WARN も同じ 1 回だけ。README の出力トピック表に 1 行足す。機体固有のものは無い。

## 7. gamma_turret_fw

- `Comm::SetMotorCommands(const rabcl::protocol::MotorCommand * cmds, uint8_t count)`（タスク文脈から。各 `id < JOINT_COUNT`）。`SendJointStates()` と同じ 100 Hz の送信スロットで、最後に渡された組を `MOTOR_COMMAND` 1 フレームで送り、送ったら消す（渡されなかったティックは送らない）。
- 値の出どころは `Controller::BuildCommand` が CAN フレームを作るときに置いている `joints_[joint].target`（脚: ランプ後の `mit.pos`、Yaw: Gimbal を通した目標角、車輪: 目標角速度）。あわせて `commanded` フラグと `effort`（脚 `mit.tff`、Yaw 出力トルク、車輪 0）を `joints_[]` に置く。**トリップ中の脚（ディセーブルフレームを送っている間）と、未イネーブル・指令未受信で送らない関節は `commanded` を立てない** → `MOTOR_COMMAND` に入らず、Command モデルのその脚は最後の目標で止まる（Actual の脚だけ落ちるので、トリップがそのまま絵に出る）。
- `BuildCommand` は CanScheduler の esp_timer コールバックから呼ばれ、そこで Comm の mutex は取れない（control.hpp のルール: Comm はタスク文脈からだけ）。そこで **`Controller::Tick`（100 Hz、タスク文脈）** が、既存のスピンロックの下で「前回 Tick 以降に `commanded` が立った関節」の `target` / `effort` を集めてフラグを落とし、`comm_.SetMotorCommands(const MotorCommand *, uint8_t count)` で一括で渡す。Comm は次の 100 Hz 送信スロットでそれを 1 フレームにして送る。「そのティック」は Tick 基準（CAN 送信から最大 10 ms 遅れる。見る用途では問題ない）。
- `main.cpp` の `LogPc` に `MOTOR_COMMAND` の送信数（または最後の脚 1 本の指令角）を足して、ログでも見えるようにする。
- README のプロトコル表・手順に追記。実機確認: P4 と PC リンクだけ（モータ電源なしでも Yaw / 脚は「指令未受信・未イネーブル」で送られない可能性があるので、確認は 24 V を入れて脚を 1 本動かしながら `ros2 topic hz /motor_commands` と `echo` で 100 Hz・値を見る）。
- コミットは実機確認後（ルール）。

## 8. rabbits_sim（偽ファーム）

- `GammaModel` に `GetMotorCommands(rabcl::protocol::MotorCommand * out, uint8_t & count)` を足す。脚はランプ後の目標（`legs_[i].ramped_target()`）、首 Yaw は `angle_[YAW]` に置く前の目標、車輪は `omega`、`effort` 0。ファームと同じく「そのティックに指令した関節だけ」: 首 Pitch / Roll は `follow_neck_pitch_roll` のときだけ、脚は BODY_POSE を一度でも受けてから、Yaw は指令を受けてから。
- `FakeFirmware` の送信で `JOINT_STATE` の次に `MOTOR_COMMAND` を `EncodeMotorCommand` で積む。
- `LoadConfig` の `linkage.*` と `leg_azimuth` は rabbits_description の読み込み関数（9.1）に置き換える。`leg.azimuth` は `config/gamma.yaml` から削る（gamma_linkage.yaml に移す。9.1）。
- `package.xml` と `.repos` に `rabbits_description` を足す。
- テスト: `GetMotorCommands` の中身（脚の目標がランプ後の値、車輪が omega、未指令の関節が入らない）、送信フレームに `MOTOR_COMMAND` が含まれる。

## 9. rabbits_description（ライブラリ化）

ミキサーに埋まっている 2 つの処理を、他パッケージから使えるライブラリ `rabbits_description`（`ament_export_targets`）に切り出す。ミキサー自身もこれを使う（振る舞いは変えない。既存テストはそのまま通る）。

### 9.1 yaml 読み込み `include/rabbits_description/linkage_params.hpp`

```cpp
namespace rabbits_description {
// gamma_linkage.yaml（linkage.* と leg_azimuth）を ROS パラメータから読む。
// 未宣言なら declare_parameter する。足りない・型が違うときは std::invalid_argument（メッセージにパラメータ名）
rabcl::LegLinkageConfig LoadLegLinkage(rclcpp::Node & node);
rabcl::BodyPostureConfig LoadBodyPosture(rclcpp::Node & node);  // linkage 込み + drop_min / drop_max / tilt_radius / leg_azimuth
struct FootprintParams { float leg_radius; float wheel_radius; double leg_azimuth[4]; };
FootprintParams LoadFootprintParams(rclcpp::Node & node);
}
```

- **`leg_azimuth` を gamma_linkage.yaml に足す**（`linkage.leg_azimuth: [-0.7854, 0.7854, -2.3562, 2.3562]`、FR, FL, BR, BL）。今はミキサーがトップレベル `leg_azimuth` を既定値つきで持ち、偽ファームが `leg.azimuth` を必須で別ファイルから読んでいて食い違っている。脚の方位角は脚の幾何なので linkage の下に置き、両方ともここから読む（ミキサーの既定値は消す。必須にする）。xacro も同じ値を `load_yaml` で使えるようにしておく（今回 xacro の変更は必須ではない）。
- 置き換え先: description の `linkage_state_publisher`（`LoadLinkage` と `leg_radius` / `wheel_radius` / `leg_azimuth` の宣言）、rabbits_sim の `gamma_fake_node`（8 章）、rabbits_gui の `imu_footprint_node`（10 章）。
- `robot.hpp` と対で更新するファイルの範囲: gamma_linkage.yaml（脚の幾何 + 方位角）と rabbits_sim の gamma.yaml（制御定数）。README の注記を合わせる。

### 9.2 接地点と胴体の置き方 `include/rabbits_description/footprint.hpp`

```cpp
namespace rabbits_description {
struct ContactPoints { double p[4][3]; };  // base 座標の接地点（FR, FL, BR, BL）
ContactPoints ContactPointsOf(const rabcl::LegPose pose[4], const FootprintParams & params);
// 4 輪接地の平面: 回転（footprint 基準の base、xyzw）と高さ。今のミキサーの Footprint() の中身
void PlaneFootprint(const ContactPoints & c, double quat_xyzw[4], double & height);
// 与えた回転で最も低い接地点が z = 0 に乗る高さ
double LowestWheelHeight(const ContactPoints & c, const double quat_xyzw[4]);
}
```

- ミキサーの `Footprint()` は `ContactPointsOf` → `PlaneFootprint` の呼び出しに置き換える。
- ミキサーに `fill_zero_joints`（既定 `[yaw_joint, pitch_joint, roll_joint]`）を足す。入力に無い名前を `position` 0（velocity / effort があれば 0）で出力に加える。実機で首のモータが未接続・未配線のときに TF の鎖（base → … → imu_link、camera_link）が切れないようにするため。入力にあればそのまま。テスト: 入力に無い名前が 0 で足される、入力にあれば足されない。
- テスト `test/test_footprint.cpp`: 4 点が同じ高さなら回転なし・高さ = drop + wheel_radius、前 2 点を下げると前下がりの回転、`LowestWheelHeight` が最低点を 0 にする。既存の `test_linkage_state_publisher.cpp` は変えない（`leg_azimuth` の既定値を使っていれば、テスト側でパラメータを渡すように直す）。

### 9.3 依存の変化

- `package.xml` は変わらない（rclcpp、tf2、rabcl のまま。rabbits_msgs は入れない）。
- CMake: `add_library(rabbits_description SHARED src/linkage_params.cpp src/footprint.cpp)` + `ament_export_targets` / `ament_export_dependencies(rclcpp rabcl)`。ミキサーと gui がリンクする。
- README に「ライブラリ」の節を足す。

## 10. rabbits_gui（新規）

ROS 2 パッケージ（ament_cmake、C++17）。GitHub `rabbits-robotics/rabbits_gui`。依存: rclcpp、sensor_msgs、geometry_msgs、tf2、tf2_ros、tf2_geometry_msgs、rabcl、rabbits_description。exec: robot_state_publisher、rviz2、xacro、ros2launch。**rabbits_msgs には依存しない**（Reference を扱わないため）。

```
rabbits_gui/
  README.md                       2 行目に CI バッジ
  .repos                          CI が取る依存: rabcl, rabbits_description
  .github/workflows/ci.yml        rabbits_description と同じ形（ubuntu-24.04 + ros:jazzy-ros-base、--packages-up-to rabbits_gui）
  include/rabbits_gui/imu_footprint_node.hpp
  src/imu_footprint_node.cpp
  config/gamma.yaml
  launch/gamma_rviz.launch.py     2 体の表示一式
  rviz/gamma.rviz                 bringup の rviz/gamma.rviz を移して 2 体に
  test/test_imu_footprint_node.cpp
  docs/superpowers/specs/（この文書）
```

### 10.1 `imu_footprint_node`

役割: Actual の胴体の置き方（`base_footprint → actual/base_link` の TF）を決めて出す。

入力:
- `imu/data`（`sensor_msgs/Imu`、frame_id `imu_link`。`orientation` はファームが REP-103 で出した IMU の姿勢（ヨー・ロール・ピッチ）を rabcl_ros2 が ZYX でクォータニオンにしたもの）。
- `joint_states`（launch で `/actual/joint_states` に。脚 4 本のモータ角 `*_leg_joint` だけ使う）。
- TF `actual/base_link → actual/imu_link`（robot_state_publisher が出す。首の角度を含む）。

出力: TF `base_footprint → actual/base_link`。`joint_states` を受けるたびに 1 回（100 Hz）。stamp は `joint_states` の stamp。

計算（`joint_states` を受けたとき）:

1. 接地点: 脚 4 本のモータ角から `rabcl::LegLinkage::Forward` で各脚の `LegPose` を求め、`ContactPointsOf` で base 座標の接地点 4 つ `p_i` を得る。解けない角のときはその脚の直前の姿勢を保つ（ミキサーと同じ）。
2. 胴体の回転 `R`（footprint 基準の base）:
   - IMU が有効（最後の `imu/data` から `imu_timeout` 以内）: `R_world_imu` = `imu/data` の orientation、`R_base_imu` = TF `actual/base_link → actual/imu_link` の回転（取れなければ単位行列、WARN 1 回）。`R_world_base = R_world_imu · R_base_imu⁻¹`。ZYX でロール・ピッチ・ヨーに分解し、ヨーを 0 にして組み直したものを `R` とする。
   - TF の鎖について: `imu_link` は URDF で yaw → pitch → roll → camera → imu と首の先にあり、robot_state_publisher は `joint_states` に現れた関節の TF しか出さない。実機の今の状態（2026-11-01）は、IMU（gamma_turret 基板）が **胴体に試験向きで仮固定**、首は未配線で yaw / pitch / roll とも JOINT_STATE に出ない。このままだと鎖が切れて毎回単位行列になるが、IMU が胴体にある今は単位行列が正しい。首が付いたあとに鎖が切れたままにならないよう、ミキサーが **`joint_states` に無い首関節を 0 で埋める**（9.2 の `fill_zero_joints`）。これで Pitch / Roll のモータが未接続でも Yaw だけ引けて、ファームの `NeckAngles{yaw, 0, 0}` と同じ扱いになり、rviz にも首とカメラのリンクが表示される。
   - IMU が無効（偽ファーム、IMU が落ちた直後）: `PlaneFootprint` の回転を `R` とする。
   - `attitude_source` パラメータで `auto`（上の切り替え）/ `imu` / `legs` に固定できる。切り替わったら INFO 1 回。
3. 高さ `h`（`height_mode`）: `lowest_wheel`（既定）= `LowestWheelHeight(c, R)`、`plane` = `PlaneFootprint` の高さ。
4. TF: translation (0, 0, h)、rotation `R`、frame_id `base_footprint`、child `actual/base_link`（いずれもパラメータ）。

### 10.2 設定 `config/gamma.yaml`

```yaml
imu_footprint_node:
  ros__parameters:
    leg_joints: [right_front_leg_joint, left_front_leg_joint, right_back_leg_joint, left_back_leg_joint]  # FR, FL, BR, BL（linkage.leg_azimuth の順）
    attitude_source: auto        # auto | imu | legs
    height_mode: lowest_wheel    # lowest_wheel | plane
    imu_timeout: 0.5             # [s] これ以上 imu/data が来なければ legs に落ちる（auto のとき）
    footprint_frame: base_footprint
    base_frame: actual/base_link
    imu_frame: actual/imu_link
```

脚リンクの寸法（`linkage.*`）は description の gamma_linkage.yaml を launch で一緒に渡す。

### 10.3 `launch/gamma_rviz.launch.py`

引数: `rviz`（既定 true。false なら rviz2 を起動せず TF と joint_states だけ出す）、`rviz_config`（既定 rabbits_gui の `rviz/gamma.rviz`）。

| ノード | 名前空間 | パラメータ・リマップ |
|---|---|---|
| `linkage_state_publisher`（description） | `command` | gamma_linkage.yaml、`base_frame: command/base_link`、`publish_footprint: true`、`motor_joint_states` → `/motor_commands` |
| `robot_state_publisher` | `command` | `robot_description` = xacro gamma.xacro、`frame_prefix: command/` |
| `linkage_state_publisher`（description） | `actual` | gamma_linkage.yaml、`base_frame: actual/base_link`、`publish_footprint: false`、`motor_joint_states` → `/motor_joint_states` |
| `robot_state_publisher` | `actual` | 同じ xacro、`frame_prefix: actual/` |
| `imu_footprint_node`（rabbits_gui） | （なし） | config/gamma.yaml + gamma_linkage.yaml。`imu/data` → `/imu/data`、`joint_states` → `/actual/joint_states` |
| `rviz2` | （なし） | `-d rviz/gamma.rviz` |

bridge はこの launch に含めない（実機か偽ファームかで変わるので bringup 側）。bringup は bridge の `joint_states` を `/motor_joint_states` にリマップして起動する（今の `rviz:=true` の分岐と同じ）。`motor_commands` はリマップ不要。

### 10.4 `rviz/gamma.rviz`

bringup の `rviz/gamma.rviz` を移し、RobotModel を 2 つにする。

| 表示名 | Description Topic | TF Prefix | Alpha |
|---|---|---|---|
| Command | `/command/robot_description` | `command` | 1.0 |
| Actual | `/actual/robot_description` | `actual` | 0.5 |

固定フレーム `base_footprint`、Grid はそのまま。TF 表示はオフ。

### 10.5 テスト（gtest。CI は rabcl 系と同じ）

ノードは `rclcpp::Node` を継承し、計算を public な関数（`Compute(joint_states, imu_or_null, R_base_imu, now) → TransformStamped` など）に切り出して ROS の通信なしに検証する（description のミキサーと同じやり方。`RABBITS_GUI_EXCLUDE_MAIN` でテスト用ライブラリ）。

`test_imu_footprint_node.cpp`:
- IMU がロール 0.1 rad を出すと TF の回転がロール 0.1、ピッチ 0、ヨー 0（ヨーを 1.0 rad 混ぜても出力のヨーは 0）。
- `R_base_imu` が単位行列（今の実機: IMU を胴体に固定）のとき、IMU の値がそのまま胴体の傾きになる。
- 首 Yaw 90°（`R_base_imu` = z 軸 90° 回転）で IMU がピッチ 0.1 を出すと、胴体はロール（符号つき）になる。
- `lowest_wheel`: 傾けたとき最も低い接地点の z が 0（誤差 1e-6）、ほかは z > 0。
- `plane`: ミキサーの出力と同じ（両方が `PlaneFootprint` を使うので同値）。
- IMU のタイムアウトで `legs` に落ち、再び来たら `imu` に戻る（時刻を引数で渡す）。
- TF が取れないとき単位行列として続行する。

## 11. rabbits_bringup（launch の差し替え）

- `gamma.launch.py`: `rviz:=true` のときの「ミキサー + robot_state_publisher + rviz2」を `rabbits_gui/launch/gamma_rviz.launch.py` の include に置き換える。bridge の `joint_states → motor_joint_states` のリマップはそのまま。`rviz:=false` の経路は変えない。
- `gamma_sim.launch.py`: 同様に置き換え、`rviz` 引数は gui の launch に渡す。
- `rviz/gamma.rviz` は rabbits_gui に移して bringup から消す。
- `package.xml` に `rabbits_gui` の exec_depend、`gamma.repos` に `rabbits_gui`。

## 12. rabbits_ws（repos）

`default_package_list.repos` と `ci.repos` に `rabbits_gui` を足す。

## 13. 設計者の判断（ユーザー未確認。違っていたら直す）

- 上りメッセージの名前は `MOTOR_COMMAND`（0x05）。下りの `JOINT_CMD` と紛れないように。ROS 側のトピックは `motor_commands`、rviz の表示名と名前空間は `command`。
- 1 関節の中身は `id, position, velocity, effort`（13 B）。位置制御の関節は `position`、速度制御の関節は `velocity` に目標を入れ、使わないほうは 0。`effort` はフィードフォワード（今は見ないが、後で指令と実トルクを比べるときに使う）。
- 「そのティックにモータへ送った関節だけ」を入れる（`JOINT_STATE` の「持っている関節だけ」と同じ考え方）。送らなかった関節はトピックに現れないので、Command モデルのその関節は最後の値で止まる。
- Command 側の胴体は 4 輪接地の平面（ミキサーの今の式）。
- Actual の高さの既定は `lowest_wheel`。`plane` も残して見比べる。
- IMU が来ない・止まったときは脚の平面に自動で落ちる（`attitude_source: auto`）。
- TF `actual/base_link → actual/imu_link` が取れないときは単位行列で続行し WARN 1 回。鎖が切れないよう、ミキサーが無い首関節を 0 で埋める（`fill_zero_joints`）。
- トリップ中の脚・送らなかった関節は `MOTOR_COMMAND` に入れない（Command モデルは最後の目標で止まり、Actual だけ落ちる）。
- ファームの `MOTOR_COMMAND` の値は `Controller::Tick`（タスク文脈）で集めて Comm に一括で渡す。esp_timer コールバックで Comm の mutex は取らない。CAN 送信から最大 10 ms 遅れる。
- `base_footprint` は接頭辞なしで 2 体共通。2 体の見分けは Alpha だけ（色は URDF のまま）。
- `leg_azimuth` は gamma_linkage.yaml の `linkage.leg_azimuth` に一本化し、ミキサーの既定値と sim の `leg.azimuth` は消す。
- ライブラリ化は「読み込み」と「接地点」の 2 ヘッダに分ける。
- Reference の同時表示を後で足すときは、ミキサー + robot_state_publisher をもう 1 組（ns `reference`）増やし、入力を作るノードを rabbits_gui に足す形になる（本設計の構成に 1 列足すだけ）。

## 13.1 ユーザーが決めたこと（2026-11-01）

- 用語: Reference（PC の指令）/ Command（マイコンがモータに出す指令）/ Actual（フィードバック）。
- 今回は Command と Actual の可視化。Reference の同時表示は後回し（偽ファーム単体で Reference を見る機能は sim にある）。
- Command はマイコンから PC に返してもらい、PC 側は JointState に写すだけにする（PC で BodyPosture を再計算しない）。
- 2 体を重ねて表示し、Actual を半透明にする。
- Actual の胴体の傾きは IMU で決める。置き方は「脚が接地しているように base_link を置く」今の考え方のまま、傾きだけ IMU の実際の値にする。高さ（最低車輪を地面に乗せる）はまずこれで作り、見え方を確認して調整する。
- 可視化ノードは新パッケージ **rabbits_gui**（`_viz` はカメラ認識と紛らわしい。将来の GUI もここ）。
- yaml 読み込みの重複は今回まとめる。置き場所は description（依存の図で確認。rabcl_ros2 は rclcpp なしのまま）。

## 14. 実装者に任せること

- ノード内部のクラス分け、ファイル名の細部、ログの文言。
- クォータニオン ↔ 回転行列 ↔ オイラー角の実装（tf2 の `tf2::Matrix3x3` / `tf2::Quaternion` を使ってよい）。
- rviz の見た目の細部（カメラ位置、Grid の大きさ）。
- ファーム側で `commanded` フラグと `target` / `effort` を `joints_[]` にどう置くか（既存のスピンロックの粒度の範囲で）。
- `BUILD_TESTING` の構成（テスト用ライブラリを `EXCLUDE_MAIN` で作るか、main を別ファイルにするか）。

## 15. 進め方

1. rabcl: `MOTOR_COMMAND` の仕様追記、エンコード・デコード、テスト。
2. rabcl_ros2: `MotorCommandsToMsg`、テスト。
3. rabbits_bridge: `motor_commands` の発行、README。
4. rabbits_description: `leg_azimuth` の移動、ライブラリ化（9 章）、ミキサーの置き換え。テストが通ることを確認。
5. rabbits_sim: `MOTOR_COMMAND` の送信、読み込み関数への置き換え、`leg.azimuth` の削除。
6. rabbits_gui: リポジトリ作成（「# rabbits_gui」の README だけの initial commit）→ `imu_footprint_node` → launch と rviz 設定。
7. rabbits_bringup: launch の差し替え、rviz 設定の移動、repos。rabbits_ws: repos。
8. 偽ファームで 2 体の表示を確認（IMU なし → `legs` に落ちる経路、Command が脚の目標、Actual がランプで追いつく様子）。
9. gamma_turret_fw: `MOTOR_COMMAND` の送信。24 V を入れて脚を動かしながら `/motor_commands` を確認してコミット。実機で IMU の傾きを確認し、`height_mode` の見え方を比べる。

実機が要るのは 9 だけ。1〜8 はユニットテストと偽ファームで進められる。ファームのサブモジュール rabcl は 1 の後に更新する。
