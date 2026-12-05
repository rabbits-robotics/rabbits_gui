// rviz のパネルの置き場所を決める補助
#ifndef RABBITS_GUI__PANEL__DOCK_PLACEMENT_HPP_
#define RABBITS_GUI__PANEL__DOCK_PLACEMENT_HPP_

#include <QWidget>

namespace rabbits_gui
{

// パネルが載っているドックを、ウィンドウの下の領域へ移す。ドックやウィンドウが見つからなければ何もしない。
// 下の領域では、あとから移したものが右に並ぶ
void PlaceDockAtBottom(QWidget * panel);

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__PANEL__DOCK_PLACEMENT_HPP_
