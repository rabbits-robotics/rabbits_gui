// InputPanel: 操作者の入力（キーとマウス）を、キー配置の絵で見せる rviz のパネル。
//   - rviz2 のノードで game_data_input（rabbits_msgs/GameDataInput）を購読する
//   - メッセージにある全キー（27 個）とマウスの 5 ボタンを描き、押しているものを塗る
//   - マウスの移動量は、直近 0.1 秒の合計を矢印で描く（右が +x、下が −y）
//   - 0.5 秒届いていなければ、全体を薄く描き、どのキーも押していない絵にする
// 時刻は rviz2 のノードの時計から取る（メッセージに時刻が無い）。bag の再生でも実機のライブでも同じに動く
#ifndef RABBITS_GUI__PANEL__INPUT_PANEL_HPP_
#define RABBITS_GUI__PANEL__INPUT_PANEL_HPP_

#include <QPaintEvent>
#include <QSize>
#include <QTimer>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/config.hpp>
#include <rviz_common/panel.hpp>

#include <rabbits_msgs/msg/game_data_input.hpp>

#include "rabbits_gui/core/input_history.hpp"

namespace rabbits_gui
{

class InputPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit InputPanel(QWidget * parent = nullptr);
  ~InputPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

  QSize sizeHint() const override;
  QSize minimumSizeHint() const override;

protected:
  void paintEvent(QPaintEvent * event) override;

private Q_SLOTS:
  // 設定に配置の記録が無い初回だけ、パネルをウィンドウの下へ移す
  void PlaceAtBottomOnce();

private:
  static constexpr int TICK_MS = 100;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<rabbits_msgs::msg::GameDataInput>::SharedPtr sub_;
  rabbits_msgs::msg::GameDataInput last_;  // 最後に受けた入力
  InputHistory history_;
  QTimer * timer_;
  bool placed_ = false;  // 配置が設定に保存されている（または初回の配置を済ませた）
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__PANEL__INPUT_PANEL_HPP_
