#include "rabbits_gui/panel/playback_panel.hpp"

#include <cmath>
#include <optional>
#include <string>

#include <QHBoxLayout>
#include <QString>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/display_group.hpp>

#include "rabbits_gui/core/replay_index.hpp"
#include "rabbits_gui/panel/dock_placement.hpp"

namespace rabbits_gui
{

namespace
{

constexpr double RATES[] = {0.1, 0.25, 0.5, 1.0, 2.0};
constexpr int DEFAULT_RATE_INDEX = 3;  // 1.0
constexpr double RATE_EPS = 1e-6;
// 軌跡の表示のクラス名。jsk のヘッダは使わず、名前だけで探す（ビルド時に jsk に依存しない）
constexpr char TRAJECTORY_CLASS[] = "jsk_rviz_plugin/TFTrajectory";

// group の下（入れ子を含む）の、有効な軌跡の表示を入れ直す
void ResetTrajectoriesIn(rviz_common::DisplayGroup * group)
{
  if (group == nullptr) {
    return;
  }
  for (int i = 0; i < group->numDisplays(); ++i) {
    rviz_common::Display * display = group->getDisplayAt(i);
    if (display == nullptr) {
      continue;
    }
    ResetTrajectoriesIn(qobject_cast<rviz_common::DisplayGroup *>(display));
    if (display->getClassId() == TRAJECTORY_CLASS && display->isEnabled()) {
      display->setEnabled(false);
      display->setEnabled(true);
    }
  }
}

QString RateText(double rate)
{
  return QString("×%1").arg(rate);
}

}  // namespace

PlaybackPanel::PlaybackPanel(QWidget * parent)
: rviz_common::Panel(parent),
  home_button_(new QPushButton("頭へ")),
  prev_button_(new QPushButton("◀ 復電")),
  play_button_(new QPushButton("再生")),
  next_button_(new QPushButton("復電 ▶")),
  rate_combo_(new QComboBox),
  time_label_(new QLabel("--:--.- / --:--.-")),
  status_label_(new QLabel),
  timeline_(new TimelineWidget),
  timer_(new QTimer(this))
{
  for (const double rate : RATES) {
    rate_combo_->addItem(RateText(rate), rate);
  }
  rate_combo_->setCurrentIndex(DEFAULT_RATE_INDEX);
  play_button_->setMinimumWidth(90);
  time_label_->setMinimumWidth(150);
  status_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

  auto * buttons = new QHBoxLayout;
  buttons->addWidget(home_button_);
  buttons->addWidget(prev_button_);
  buttons->addWidget(play_button_);
  buttons->addWidget(next_button_);
  buttons->addWidget(rate_combo_);
  buttons->addWidget(time_label_);
  buttons->addWidget(status_label_, 1);
  auto * layout = new QVBoxLayout;
  layout->setContentsMargins(6, 4, 6, 4);
  layout->addLayout(buttons);
  layout->addWidget(timeline_);
  setLayout(layout);
  setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);

  connect(home_button_, &QPushButton::clicked, this, &PlaybackPanel::OnHome);
  connect(prev_button_, &QPushButton::clicked, this, &PlaybackPanel::OnPrevJump);
  connect(play_button_, &QPushButton::clicked, this, &PlaybackPanel::OnPlayPause);
  connect(next_button_, &QPushButton::clicked, this, &PlaybackPanel::OnNextJump);
  connect(
    rate_combo_, QOverload<int>::of(&QComboBox::activated), this, &PlaybackPanel::OnRateChosen);
  connect(timeline_, &TimelineWidget::Dragged, this, &PlaybackPanel::OnDragged);
  connect(timeline_, &TimelineWidget::Released, this, &PlaybackPanel::OnReleased);
  connect(timer_, &QTimer::timeout, this, &PlaybackPanel::OnTick);
}

PlaybackPanel::~PlaybackPanel() = default;

void PlaybackPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  client_ = std::make_unique<PlayerClient>(node_);

  if (!node_->has_parameter("replay_index")) {
    node_->declare_parameter<std::string>("replay_index", "");
  }
  const std::string path = node_->get_parameter("replay_index").as_string();
  std::string error = "パラメータ replay_index が空";
  const std::optional<ReplayIndex> index =
    path.empty() ? std::nullopt : LoadReplayIndex(path, &error);
  if (index.has_value()) {
    model_ = std::make_unique<PlaybackModel>(*index);
    timeline_->SetModel(model_.get());
    bag_name_ = QString::fromStdString(index->source_bag);
    status_label_->setText(bag_name_);
    status_label_->setToolTip(QString::fromStdString(path));
  } else {
    status_label_->setText("索引なし");
    status_label_->setToolTip(QString::fromStdString(error));
  }

  OnTick();
  timer_->start(TICK_MS);
  // 設定の読み込み（load と、ウィンドウの配置の復元）が全部済んでから配置を見る
  QTimer::singleShot(0, this, &PlaybackPanel::PlaceAtBottomOnce);
}

void PlaybackPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  bool placed = false;
  if (config.mapGetBool("Placed", &placed)) {
    placed_ = placed;
  }
}

void PlaybackPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Placed", true);
}

void PlaybackPanel::PlaceAtBottomOnce()
{
  if (placed_) {
    return;
  }
  placed_ = true;
  PlaceDockAtBottom(this);
}

int64_t PlaybackPanel::NowNs() const
{
  return node_->get_clock()->now().nanoseconds();
}

void PlaybackPanel::SelectRate(double rate)
{
  for (int i = 0; i < rate_combo_->count(); ++i) {
    if (std::abs(rate_combo_->itemData(i).toDouble() - rate) < RATE_EPS) {
      rate_combo_->setCurrentIndex(i);
      return;
    }
  }
  // 選択肢に無い速度（launch の rate 引数など）は足して選ぶ
  rate_combo_->addItem(RateText(rate), rate);
  rate_combo_->setCurrentIndex(rate_combo_->count() - 1);
}

void PlaybackPanel::OnTick()
{
  if (++tick_count_ % REFRESH_EVERY == 0) {
    client_->Refresh();
  }
  const bool available = client_->Available();
  const bool usable = model_ != nullptr && available;
  home_button_->setEnabled(usable);
  play_button_->setEnabled(usable);
  rate_combo_->setEnabled(usable);
  timeline_->setEnabled(usable);
  if (model_ == nullptr) {
    prev_button_->setEnabled(false);
    next_button_->setEnabled(false);
    return;
  }
  status_label_->setStyleSheet(available ? "" : "color: #ff9f0a;");
  status_label_->setText(available ? bag_name_ : QString("プレーヤーなし"));

  const int64_t now = NowNs();
  // 再生が飛んだら（シーク、ループで頭に戻る）、軌跡の線を消す。飛んだ直後は、rviz がまだ古い位置を持っていて
  // 点を 1 つ足すことがあるので、少し置いてもう一度消す
  if (has_last_now_ && PlaybackModel::TimeJumped(last_now_ns_, now)) {
    ResetTrajectory();
    trajectory_settle_ = TRAJECTORY_SETTLE_TICKS;
  } else if (trajectory_settle_ > 0 && --trajectory_settle_ == 0) {
    ResetTrajectory();
  }
  has_last_now_ = true;
  last_now_ns_ = now;
  const bool paused = client_->paused();
  // 終点の手前で止める（--loop で頭に戻る前に）
  if (available && !paused && model_->AtEnd(now, client_->rate())) {
    client_->SetPaused(true);
  }

  timeline_->SetValue(model_->SliderFromTime(now));
  const int64_t shown = timeline_->dragging() ? model_->TimeFromSlider(timeline_->value()) : now;
  time_label_->setText(
    QString::fromStdString(model_->FormatElapsed(shown) + " / " + model_->FormatLength()));
  play_button_->setText(paused ? "再生" : "一時停止");
  prev_button_->setEnabled(usable && model_->PrevJump(now).has_value());
  next_button_->setEnabled(usable && model_->NextJump(now).has_value());

  if (rate_hold_ > 0) {
    --rate_hold_;
  } else if (available &&
    std::abs(rate_combo_->currentData().toDouble() - client_->rate()) > RATE_EPS)
  {
    SelectRate(client_->rate());
  }
}

void PlaybackPanel::ResetTrajectory()
{
  rviz_common::DisplayContext * context = getDisplayContext();
  if (context != nullptr) {
    ResetTrajectoriesIn(context->getRootDisplayGroup());
  }
}

void PlaybackPanel::OnHome()
{
  client_->Seek(model_->start_ns());
}

void PlaybackPanel::OnPrevJump()
{
  const std::optional<int64_t> target = model_->PrevJump(NowNs());
  if (target.has_value()) {
    client_->Seek(*target);
  }
}

void PlaybackPanel::OnNextJump()
{
  const std::optional<int64_t> target = model_->NextJump(NowNs());
  if (target.has_value()) {
    client_->Seek(*target);
  }
}

void PlaybackPanel::OnPlayPause()
{
  if (!client_->paused()) {
    client_->SetPaused(true);
    return;
  }
  if (model_->AtEnd(NowNs(), client_->rate())) {
    client_->Seek(model_->start_ns());  // 終点で止まっているときは、頭から
  }
  client_->SetPaused(false);
}

void PlaybackPanel::OnRateChosen(int index)
{
  rate_hold_ = RATE_HOLD_TICKS;
  client_->SetRate(rate_combo_->itemData(index).toDouble());
}

void PlaybackPanel::OnDragged(int value)
{
  time_label_->setText(
    QString::fromStdString(
      model_->FormatElapsed(model_->TimeFromSlider(value)) + " / " + model_->FormatLength()));
}

void PlaybackPanel::OnReleased(int value)
{
  client_->Seek(model_->ClampSeek(model_->TimeFromSlider(value), client_->rate()));
}

}  // namespace rabbits_gui

PLUGINLIB_EXPORT_CLASS(rabbits_gui::PlaybackPanel, rviz_common::Panel)
