#include "rabbits_gui/panel/timeline_widget.hpp"

#include <algorithm>
#include <cmath>

#include <QColor>
#include <QPainter>
#include <QPen>

namespace rabbits_gui
{

TimelineWidget::TimelineWidget(QWidget * parent)
: QWidget(parent)
{
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
}

void TimelineWidget::SetModel(const PlaybackModel * model)
{
  model_ = model;
  update();
}

void TimelineWidget::SetValue(int value)
{
  if (dragging_) {
    return;
  }
  const int clamped = std::clamp(value, 0, PlaybackModel::SLIDER_MAX);
  if (clamped != value_) {
    value_ = clamped;
    update();
  }
}

QSize TimelineWidget::sizeHint() const
{
  return QSize(400, HEIGHT);
}

QSize TimelineWidget::minimumSizeHint() const
{
  return QSize(120, HEIGHT);
}

int TimelineWidget::XFromValue(int value) const
{
  const int span = std::max(1, width() - 2 * MARGIN);
  return MARGIN + static_cast<int>(
    std::lround(static_cast<double>(span) * value / PlaybackModel::SLIDER_MAX));
}

int TimelineWidget::ValueFromX(int x) const
{
  const int span = std::max(1, width() - 2 * MARGIN);
  const double ratio = static_cast<double>(x - MARGIN) / span;
  return std::clamp(
    static_cast<int>(std::lround(ratio * PlaybackModel::SLIDER_MAX)), 0,
    PlaybackModel::SLIDER_MAX);
}

void TimelineWidget::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);
  const bool active = isEnabled() && model_ != nullptr;
  const int left = XFromValue(0);
  const int right = XFromValue(PlaybackModel::SLIDER_MAX);

  // 帯の下地
  painter.fillRect(left, BAND_TOP, right - left, BAND_HEIGHT, QColor(60, 60, 60));
  if (model_ != nullptr) {
    // 機体が生きていた区間
    const QColor band = active ? QColor(48, 209, 88) : QColor(110, 110, 110);
    for (const Span & span : model_->alive()) {
      const int x0 = XFromValue(model_->SliderFromTime(span.start_ns));
      const int x1 = XFromValue(model_->SliderFromTime(span.end_ns));
      painter.fillRect(x0, BAND_TOP, std::max(2, x1 - x0), BAND_HEIGHT, band);
    }
    // 復電の印
    const QColor mark = active ? QColor(255, 69, 58) : QColor(150, 150, 150);
    for (const int64_t jump : model_->jump_marks()) {
      const int x = XFromValue(model_->SliderFromTime(jump));
      painter.fillRect(x - 1, BAND_TOP - 3, 3, BAND_HEIGHT + 6, mark);
    }
  }

  // つまみが動く線（始点から今の位置までを強調）
  const int handle_x = XFromValue(value_);
  painter.setPen(QPen(QColor(120, 120, 120), 4, Qt::SolidLine, Qt::RoundCap));
  painter.drawLine(left, TRACK_Y, right, TRACK_Y);
  if (active) {
    painter.setPen(QPen(QColor(10, 132, 255), 4, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(left, TRACK_Y, handle_x, TRACK_Y);
  }
  // つまみ
  painter.setPen(QPen(QColor(40, 40, 40), 1));
  painter.setBrush(active ? QColor(245, 245, 245) : QColor(160, 160, 160));
  painter.drawEllipse(QPoint(handle_x, TRACK_Y), HANDLE_RADIUS, HANDLE_RADIUS);
}

void TimelineWidget::mousePressEvent(QMouseEvent * event)
{
  if (event->button() != Qt::LeftButton || model_ == nullptr) {
    return;
  }
  dragging_ = true;
  value_ = ValueFromX(event->pos().x());
  update();
  Q_EMIT Dragged(value_);
}

void TimelineWidget::mouseMoveEvent(QMouseEvent * event)
{
  if (!dragging_) {
    return;
  }
  value_ = ValueFromX(event->pos().x());
  update();
  Q_EMIT Dragged(value_);
}

void TimelineWidget::mouseReleaseEvent(QMouseEvent * event)
{
  if (!dragging_ || event->button() != Qt::LeftButton) {
    return;
  }
  value_ = ValueFromX(event->pos().x());
  dragging_ = false;
  update();
  Q_EMIT Released(value_);
}

}  // namespace rabbits_gui
