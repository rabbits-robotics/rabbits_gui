#include "rabbits_gui/panel/input_panel.hpp"

#include <algorithm>
#include <cmath>

#include <QColor>
#include <QFont>
#include <QPainter>
#include <QPen>
#include <QPointF>
#include <QRect>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>

#include "rabbits_gui/panel/dock_placement.hpp"

namespace rabbits_gui
{

namespace
{

using InputMsg = rabbits_msgs::msg::GameDataInput;

// 寸法 [px]
constexpr int MARGIN = 6;
constexpr int KEY_H = 24;
constexpr int KEY_W = 28;
constexpr int GAP = 3;
constexpr int ROW_PITCH = KEY_H + GAP;
constexpr int ROWS = 5;
constexpr int MOUSE_X = 262;      // マウスの絵の左端（キーボードの右）
constexpr int MOUSE_W = 64;
constexpr int BUTTON_H = 40;      // 左右ボタンの高さ
constexpr int PANEL_W = MOUSE_X + MOUSE_W + MARGIN;
constexpr int PANEL_H = 2 * MARGIN + ROWS * ROW_PITCH - GAP;
constexpr double ARROW_SCALE = 0.6;   // マウスの移動量 1 あたりの矢印の長さ [px]
constexpr double ARROW_MAX = 30.0;    // 矢印の長さの上限 [px]
constexpr double ARROW_MIN = 2.0;     // これより短い矢印は描かない
constexpr double STALE_OPACITY = 0.35;

struct Key
{
  const char * label;
  int row;
  int x;  // 行の中の左端（MARGIN からの距離）
  int w;
  bool InputMsg::* pressed;
};

// メッセージにある全キー（27 個）を、キーボードの並びで置く
const Key KEYS[] = {
  {"1", 0, 14, KEY_W, &InputMsg::key_1},
  {"2", 0, 45, KEY_W, &InputMsg::key_2},
  {"3", 0, 76, KEY_W, &InputMsg::key_3},
  {"4", 0, 107, KEY_W, &InputMsg::key_4},
  {"5", 0, 138, KEY_W, &InputMsg::key_5},
  {"Tab", 1, 0, 40, &InputMsg::key_tab},
  {"Q", 1, 43, KEY_W, &InputMsg::key_q},
  {"W", 1, 74, KEY_W, &InputMsg::key_w},
  {"E", 1, 105, KEY_W, &InputMsg::key_e},
  {"R", 1, 136, KEY_W, &InputMsg::key_r},
  {"T", 1, 167, KEY_W, &InputMsg::key_t},
  {"A", 2, 50, KEY_W, &InputMsg::key_a},
  {"S", 2, 81, KEY_W, &InputMsg::key_s},
  {"D", 2, 112, KEY_W, &InputMsg::key_d},
  {"F", 2, 143, KEY_W, &InputMsg::key_f},
  {"G", 2, 174, KEY_W, &InputMsg::key_g},
  {"H", 2, 205, KEY_W, &InputMsg::key_h},
  {"Shift", 3, 0, 60, &InputMsg::key_shift},
  {"Z", 3, 63, KEY_W, &InputMsg::key_z},
  {"X", 3, 94, KEY_W, &InputMsg::key_x},
  {"C", 3, 125, KEY_W, &InputMsg::key_c},
  {"V", 3, 156, KEY_W, &InputMsg::key_v},
  {"B", 3, 187, KEY_W, &InputMsg::key_b},
  {"Ctrl", 4, 0, 40, &InputMsg::key_ctrl},
  {"Alt", 4, 43, 40, &InputMsg::key_alt},
  {"Space", 4, 86, 110, &InputMsg::key_space},
  {"Enter", 4, 199, 50, &InputMsg::key_enter},
};

const QColor KEY_COLOR(70, 70, 70);
const QColor PRESSED_COLOR(10, 132, 255);
const QColor BORDER_COLOR(30, 30, 30);
const QColor TEXT_COLOR(240, 240, 240);
const QColor ARROW_COLOR(255, 214, 10);

void DrawCell(QPainter & painter, const QRect & rect, const char * label, bool pressed)
{
  painter.setPen(QPen(BORDER_COLOR, 1));
  painter.setBrush(pressed ? PRESSED_COLOR : KEY_COLOR);
  painter.drawRoundedRect(rect, 3, 3);
  painter.setPen(TEXT_COLOR);
  painter.drawText(rect, Qt::AlignCenter, label);
}

}  // namespace

InputPanel::InputPanel(QWidget * parent)
: rviz_common::Panel(parent), timer_(new QTimer(this))
{
  setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
  connect(timer_, &QTimer::timeout, this, QOverload<>::of(&InputPanel::update));
}

InputPanel::~InputPanel() = default;

QSize InputPanel::sizeHint() const
{
  return QSize(PANEL_W, PANEL_H);
}

QSize InputPanel::minimumSizeHint() const
{
  return sizeHint();
}

void InputPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  sub_ = node_->create_subscription<InputMsg>(
    "game_data_input", 10,
    [this](const InputMsg::SharedPtr msg) {
      last_ = *msg;
      history_.Add(
        node_->get_clock()->now().nanoseconds(), msg->mouse_delta_x, msg->mouse_delta_y);
    });
  timer_->start(TICK_MS);
  // 設定の読み込み（load と、ウィンドウの配置の復元）が全部済んでから配置を見る
  QTimer::singleShot(0, this, &InputPanel::PlaceAtBottomOnce);
}

void InputPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  bool placed = false;
  if (config.mapGetBool("Placed", &placed)) {
    placed_ = placed;
  }
}

void InputPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Placed", true);
}

void InputPanel::PlaceAtBottomOnce()
{
  if (placed_) {
    return;
  }
  placed_ = true;
  PlaceDockAtBottom(this);
}

void InputPanel::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);
  QFont font = painter.font();
  font.setPointSize(8);
  painter.setFont(font);

  const int64_t now = node_ ? node_->get_clock()->now().nanoseconds() : 0;
  // 入力が届いていないときは薄く描き、最後に押していたキーは残さない
  const bool stale = history_.Stale(now);
  if (stale) {
    painter.setOpacity(STALE_OPACITY);
  }
  const InputMsg none;
  const InputMsg & shown = stale ? none : last_;

  // キーボード
  for (const Key & key : KEYS) {
    const QRect rect(MARGIN + key.x, MARGIN + key.row * ROW_PITCH, key.w, KEY_H);
    DrawCell(painter, rect, key.label, shown.*(key.pressed));
  }

  // マウス: 上に左右のボタンとホイール、下の胴体にサイドボタンと移動量の矢印
  const int top = MARGIN;
  const int half = (MOUSE_W - GAP) / 2;
  DrawCell(painter, QRect(MOUSE_X, top, half, BUTTON_H), "L", shown.mouse_left_button);
  DrawCell(
    painter, QRect(MOUSE_X + half + GAP, top, half, BUTTON_H), "R", shown.mouse_right_button);
  DrawCell(
    painter, QRect(MOUSE_X + MOUSE_W / 2 - 7, top + 8, 14, 22), "", shown.mouse_wheel_button);
  const QRect body(MOUSE_X, top + BUTTON_H + GAP, MOUSE_W, PANEL_H - 2 * MARGIN - BUTTON_H - GAP);
  painter.setPen(QPen(BORDER_COLOR, 1));
  painter.setBrush(KEY_COLOR);
  painter.drawRoundedRect(body, 6, 6);
  const QRect side_1(body.left() + 3, body.top() + 6, 12, 20);
  const QRect side_2(body.left() + 3, body.top() + 30, 12, 20);
  DrawCell(painter, side_1, "1", shown.mouse_side_1_button);
  DrawCell(painter, side_2, "2", shown.mouse_side_2_button);

  // 移動量の矢印（メッセージは右が +x、下が −y。画面は下が +y なので y を反転する）
  int dx = 0;
  int dy = 0;
  history_.Sum(now, dx, dy);
  double vx = dx * ARROW_SCALE;
  double vy = -dy * ARROW_SCALE;
  const double length = std::hypot(vx, vy);
  if (length >= ARROW_MIN) {
    const double scale = std::min(1.0, ARROW_MAX / length);
    vx *= scale;
    vy *= scale;
    const QPointF center(body.center().x() + 6, body.center().y());
    const QPointF tip(center.x() + vx, center.y() + vy);
    painter.setPen(QPen(ARROW_COLOR, 3, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(center, tip);
    // 矢じり
    const double angle = std::atan2(vy, vx);
    const double head = 7.0;
    for (const double side : {-1.0, 1.0}) {
      const double a = angle + side * 2.6;
      painter.drawLine(tip, QPointF(tip.x() + head * std::cos(a), tip.y() + head * std::sin(a)));
    }
  }
}

}  // namespace rabbits_gui

PLUGINLIB_EXPORT_CLASS(rabbits_gui::InputPanel, rviz_common::Panel)
