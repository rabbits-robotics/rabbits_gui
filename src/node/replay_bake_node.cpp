// replay_bake: 元の bag から再生用 bag と索引を作って終わる（常駐しない）。
// パラメータ: bag（必須。元の bag のフォルダ）、output（既定は <bag>.replay）、force（最新でも作り直す）
// 終了コード: 成功 0、失敗 1
#include <exception>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "rabbits_gui/core/replay_bake.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("replay_bake");
  rabbits_gui::BakeOptions options;
  options.bag_uri = node->declare_parameter<std::string>("bag", "");
  options.output_uri = node->declare_parameter<std::string>("output", "");
  options.force = node->declare_parameter<bool>("force", false);

  int code = 0;
  if (options.bag_uri.empty()) {
    RCLCPP_ERROR(node->get_logger(), "parameter 'bag' is required (folder of the source bag)");
    code = 1;
  } else {
    try {
      // Ctrl-C（rclcpp のシグナルハンドラがコンテキストを止める）で、焼き込みを途中でやめる
      const rabbits_gui::BakeReport report =
        rabbits_gui::RunBake(options, []() {return !rclcpp::ok();});
      const rabbits_gui::ReplayIndex & index = report.index;
      RCLCPP_INFO(
        node->get_logger(), "%s: %s",
        report.status == rabbits_gui::BakeStatus::BAKED ? "baked" : "up to date",
        report.output_uri.c_str());
      RCLCPP_INFO(
        node->get_logger(),
        "length %.1f s (dropped %.1f s before the last clock jump), "
        "%zu alive span(s), %zu reboot jump(s), %lu message(s) written",
        static_cast<double>(index.end_ns - index.start_ns) * 1e-9,
        static_cast<double>(index.dropped_ns) * 1e-9,
        index.alive.size(), index.reboot_jumps.size(),
        static_cast<unsigned long>(report.messages_written));
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node->get_logger(), "%s", e.what());
      code = 1;
    }
  }
  rclcpp::shutdown();
  return code;
}
