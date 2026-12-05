// 画面に出す値まわりで受け渡すデータの型。処理は持たない
#ifndef RABBITS_GUI__TYPES__VIEW_TYPES_HPP_
#define RABBITS_GUI__TYPES__VIEW_TYPES_HPP_

#include <string>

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

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__TYPES__VIEW_TYPES_HPP_
