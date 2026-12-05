// 画面に出す値まわりで受け渡すデータの型。処理は持たない
#ifndef RABBITS_GUI__TYPES__VIEW_TYPES_HPP_
#define RABBITS_GUI__TYPES__VIEW_TYPES_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace rabbits_gui
{

// グラフにする関節
struct PlotJoint
{
  std::string joint;       // URDF の関節名
  std::string short_name;  // トピック名に使う短い名前（例: yaw、wheel_fr、leg_bl）
};

// グラフに出す値 1 つ
struct PlotValue
{
  std::string short_name;
  float value;
};

// 指令（reference_command）からモードを読むときの決まり。既定は rabbits_interface が出している値
struct StatusRules
{
  std::string chassis_mode = "chassis";
  uint8_t spin_value = 1;       // chassis モードがこの値なら無限回転
  std::string speed_mode = "speed";
  uint8_t slow_value = 0;       // speed モードがこの値なら低速（1 が既定の走り）
  float crouch_height = 0.3f;   // body_height がこれ未満ならしゃがみ（既定の車高は 0.75、しゃがみは 0.0）
  float lean_roll = 0.05f;      // |body_roll| がこれを超えたらリーン（負 = 左、正 = 右。リーンは ±0.15）
};

// テキストに使う、指令の中身
struct ReferenceView
{
  bool valid = false;  // 新しい reference_command を受けている
  std::vector<std::string> mode_name;
  std::vector<uint8_t> mode_value;
  float body_height = 0.0f;
  float body_roll = 0.0f;
};

// テキストに使う、ゲーム側の機体の状態
struct RobotView
{
  bool valid = false;  // 新しい game_data_robot を受けている
  uint16_t hp = 0;
  uint16_t max_hp = 0;
  uint16_t heat = 0;
  uint16_t max_heat = 0;
};

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__TYPES__VIEW_TYPES_HPP_
