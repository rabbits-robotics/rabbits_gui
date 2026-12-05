// TimelineWidget: 再生パネルのスライダー。つまみに加えて、機体が生きていた区間の帯と、復電の印を描く。
//   - 値は 0〜PlaybackModel::SLIDER_MAX。時刻との対応は PlaybackModel に任せる
//   - つまみを押している間は、外からの SetValue を無視する（再生で進む時刻に引き戻されないように）
#ifndef RABBITS_GUI__PANEL__TIMELINE_WIDGET_HPP_
#define RABBITS_GUI__PANEL__TIMELINE_WIDGET_HPP_

#include <QMouseEvent>
#include <QPaintEvent>
#include <QSize>
#include <QWidget>

#include "rabbits_gui/core/playback_model.hpp"

namespace rabbits_gui
{

class TimelineWidget : public QWidget
{
  Q_OBJECT

public:
  explicit TimelineWidget(QWidget * parent = nullptr);

  // 帯と印の出どころ。索引が無いときは nullptr。持ち主は呼び出し側で、この部品より長く生かす
  void SetModel(const PlaybackModel * model);
  // 0〜SLIDER_MAX。ドラッグ中は無視する
  void SetValue(int value);
  int value() const {return value_;}
  bool dragging() const {return dragging_;}

  QSize sizeHint() const override;
  QSize minimumSizeHint() const override;

Q_SIGNALS:
  // ドラッグ中、つまみが動くたび
  void Dragged(int value);
  // 離したとき（クリックだけでも出る）
  void Released(int value);

protected:
  void paintEvent(QPaintEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void mouseReleaseEvent(QMouseEvent * event) override;

private:
  static constexpr int MARGIN = 12;       // 左右の余白 [px]（つまみの半径ぶん）
  static constexpr int BAND_TOP = 3;      // 帯の上端 [px]
  static constexpr int BAND_HEIGHT = 9;   // 帯の高さ [px]
  static constexpr int TRACK_Y = 22;      // つまみが動く線の高さ [px]
  static constexpr int HANDLE_RADIUS = 7;
  static constexpr int HEIGHT = 34;

  int XFromValue(int value) const;
  int ValueFromX(int x) const;

  const PlaybackModel * model_ = nullptr;
  int value_ = 0;
  bool dragging_ = false;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__PANEL__TIMELINE_WIDGET_HPP_
