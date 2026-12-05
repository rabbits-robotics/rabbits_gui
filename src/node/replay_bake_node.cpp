// replay_bake: 元の bag から再生用 bag と索引を作って終わる（常駐しない）。
// パラメータ:
//   bag（必須。元の bag のフォルダ）、output（既定は <bag>.replay）、force（最新でも作り直す）
//   odom（既定 true）: オドメトリ（床の上の位置と向き）を /tf に足す。false なら、原点に固定の TF を足す
//     （再生の rviz 設定は固定フレームが odom なので、どちらでも同じ設定で見られる）。true のときは、次が要る
//     wheel.wheel_d、wheel.body_d、wheel.sign、chassis.rot_sign（偽ファームの定数。rabbits_sim の config/gamma.yaml の値）
//     wheel_joints（FR, FL, BR, BL の順の関節名）
// 終了コード: 成功 0、失敗 1
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "rabbits_gui/core/replay_bake.hpp"
#include "rabbits_gui/node/odometry_addon.hpp"

namespace
{

// ハッシュに入れないパラメータ（焼き込みの中身を変えないもの）
bool IsHashed(const std::string & name)
{
  return name != "bag" && name != "output" && name != "force" && name != "use_sim_time" &&
         name != "start_type_description_service" && name.rfind("qos_overrides.", 0) != 0;
}

// ノードの全パラメータ（上の除外を除く）のハッシュ。定数を変えたら、再生用 bag を作り直すため
std::string HashNodeParams(rclcpp::Node & node)
{
  std::vector<std::pair<std::string, std::string>> name_values;
  for (const std::string & name : node.list_parameters({}, 0).names) {
    if (IsHashed(name)) {
      name_values.emplace_back(name, node.get_parameter(name).value_to_string());
    }
  }
  return rabbits_gui::HashParams(name_values);
}

// 必須のパラメータ。足りない、型が違うときは std::runtime_error（パラメータ名を入れる）
template<typename T>
T Require(rclcpp::Node & node, const std::string & name)
{
  try {
    return node.declare_parameter<T>(name);
  } catch (const std::exception & e) {
    throw std::runtime_error("parameter '" + name + "' is required (" + e.what() + ")");
  }
}

rabbits_gui::OdometryAddonConfig LoadOdometryConfig(rclcpp::Node & node)
{
  rabbits_gui::OdometryAddonConfig config;
  config.odometry.wheel_d = Require<double>(node, "wheel.wheel_d");
  config.odometry.body_d = Require<double>(node, "wheel.body_d");
  config.odometry.wheel_sign = Require<double>(node, "wheel.sign");
  config.odometry.rot_sign = Require<double>(node, "chassis.rot_sign");
  config.wheel_joints = Require<std::vector<std::string>>(node, "wheel_joints");
  return config;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("replay_bake");
  rabbits_gui::BakeOptions options;
  options.bag_uri = node->declare_parameter<std::string>("bag", "");
  options.output_uri = node->declare_parameter<std::string>("output", "");
  options.force = node->declare_parameter<bool>("force", false);
  const bool odom = node->declare_parameter<bool>("odom", true);

  int code = 0;
  if (options.bag_uri.empty()) {
    RCLCPP_ERROR(node->get_logger(), "parameter 'bag' is required (folder of the source bag)");
    code = 1;
  } else {
    try {
      std::unique_ptr<rabbits_gui::OdometryAddon> odometry;
      std::vector<rabbits_gui::BakeAddon *> addons;
      if (!odom) {
        rabbits_gui::OdometryAddonConfig fixed;
        fixed.integrate = false;
        odometry = std::make_unique<rabbits_gui::OdometryAddon>(fixed);
      } else {
        try {
          odometry = std::make_unique<rabbits_gui::OdometryAddon>(LoadOdometryConfig(*node));
        } catch (const std::exception & e) {
          throw std::runtime_error(
                  std::string(e.what()) +
                  ". Odometry needs the wheel constants and the joint names " +
                  "(rabbits_bringup gamma_replay.launch.py passes them). " +
                  "Pass odom:=false to bake without odometry");
        }
      }
      addons.push_back(odometry.get());
      options.params_hash = HashNodeParams(*node);

      // Ctrl-C（rclcpp のシグナルハンドラがコンテキストを止める）で、焼き込みを途中でやめる
      const rabbits_gui::BakeReport report =
        rabbits_gui::RunBake(options, []() {return !rclcpp::ok();}, addons);
      const rabbits_gui::ReplayIndex & index = report.index;
      RCLCPP_INFO(
        node->get_logger(), "%s: %s",
        report.status == rabbits_gui::BakeStatus::BAKED ? "baked" : "up to date",
        report.output_uri.c_str());
      RCLCPP_INFO(
        node->get_logger(),
        "length %.1f s (dropped %.1f s before the last clock jump), "
        "%zu alive span(s), %zu reboot jump(s), %lu message(s) written (%lu added%s)",
        static_cast<double>(index.end_ns - index.start_ns) * 1e-9,
        static_cast<double>(index.dropped_ns) * 1e-9,
        index.alive.size(), index.reboot_jumps.size(),
        static_cast<unsigned long>(report.messages_written),
        static_cast<unsigned long>(report.messages_added),
        odom ? " for odometry" : " to fix odom at the origin, odometry is off");
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node->get_logger(), "%s", e.what());
      code = 1;
    }
  }
  rclcpp::shutdown();
  return code;
}
