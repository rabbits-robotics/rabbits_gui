// PlaybackPanel: bag の再生を操作する rviz のパネル。
//   - 索引（replay_index.yaml）のパスは、rviz2 のノードのパラメータ replay_index で受ける。
//     読めなければ「索引なし」と表示して全部を無効にする（rviz は落とさない）
//   - 今の時刻は rviz2 のノードの時計（sim time）から取る
//   - プレーヤーの操作は PlayerClient、どこへ飛ぶか・いつ止めるか・表示の文字列は PlaybackModel に任せる
//   - 100 ms ごとに表示を更新し、再生中に終点の手前まで来たら一時停止を掛ける
//     （プレーヤーは --loop で起動する前提。止め損ねても、頭に戻って再生が続くだけ）
#ifndef RABBITS_GUI__PANEL__PLAYBACK_PANEL_HPP_
#define RABBITS_GUI__PANEL__PLAYBACK_PANEL_HPP_

#include <memory>

#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QTimer>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/config.hpp>
#include <rviz_common/panel.hpp>

#include "rabbits_gui/core/playback_model.hpp"
#include "rabbits_gui/node/player_client.hpp"
#include "rabbits_gui/panel/timeline_widget.hpp"

namespace rabbits_gui
{

class PlaybackPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit PlaybackPanel(QWidget * parent = nullptr);
  ~PlaybackPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void OnTick();
  void OnHome();
  void OnPrevJump();
  void OnPlayPause();
  void OnNextJump();
  void OnRateChosen(int index);
  void OnDragged(int value);
  void OnReleased(int value);
  // 設定に配置の記録が無い初回だけ、パネルをウィンドウの下へ移す
  void PlaceAtBottomOnce();

private:
  static constexpr int TICK_MS = 100;
  static constexpr int REFRESH_EVERY = 5;    // この回数の周期ごとにプレーヤーの状態を問い合わせる
  static constexpr int RATE_HOLD_TICKS = 10;  // 速度を選んだあと、この周期の間はプレーヤーの値で上書きしない
  static constexpr int TRAJECTORY_SETTLE_TICKS = 3;  // 再生が飛んでからこの周期のあとに、軌跡の線をもう一度消す

  int64_t NowNs() const;
  void SelectRate(double rate);
  // rviz の中の軌跡の表示（jsk_rviz_plugin/TFTrajectory）を無効 → 有効に入れ直して、線を消す。
  // この表示は rviz の時刻で点をためるので、再生が飛ぶと、古い線と、古い位置から新しい位置への直線が残る
  void ResetTrajectory();

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<PlaybackModel> model_;  // 索引が読めなければ空
  std::unique_ptr<PlayerClient> client_;

  QPushButton * home_button_;
  QPushButton * prev_button_;
  QPushButton * play_button_;
  QPushButton * next_button_;
  QComboBox * rate_combo_;
  QLabel * time_label_;
  QLabel * status_label_;
  TimelineWidget * timeline_;
  QTimer * timer_;

  QString bag_name_;  // 索引の source_bag
  int tick_count_ = 0;
  int rate_hold_ = 0;
  bool has_last_now_ = false;
  int64_t last_now_ns_ = 0;          // 前の周期で読んだ時刻
  int trajectory_settle_ = 0;        // 0 より大きい間、周期ごとに減らし、0 になったら線をもう一度消す
  bool placed_ = false;  // 配置が設定に保存されている（または初回の配置を済ませた）
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__PANEL__PLAYBACK_PANEL_HPP_
