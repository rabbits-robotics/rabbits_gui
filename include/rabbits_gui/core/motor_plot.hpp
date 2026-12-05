// モータごとのグラフ（rviz の Plotter2D）に出す値を、JointState の中身から取り出す
#ifndef RABBITS_GUI__CORE__MOTOR_PLOT_HPP_
#define RABBITS_GUI__CORE__MOTOR_PLOT_HPP_

#include <string>
#include <vector>

#include "rabbits_gui/types/view_types.hpp"

namespace rabbits_gui
{

// joints に載っている関節のうち、names にあって efforts に値があるものだけ、effort の絶対値を返す（joints の順）。
//   - 関節は名前で引く（names の並びは、関節が増減すると変わる）
//   - 絶対値にするのは、Plotter2D の色（上限に近づくと変わる）が負の値で効かないため
//   - NaN は返さない
std::vector<PlotValue> EffortPlotValues(
  const std::vector<PlotJoint> & joints, const std::vector<std::string> & names,
  const std::vector<double> & efforts);

// joints に載っている関節のうち、names にあって temperatures に値があるものだけ、温度を返す（joints の順）。
//   - 関節は名前で引く
//   - 値はそのまま返す（絶対値にしない、範囲に収めない）
//   - NaN は返さない
std::vector<PlotValue> TemperaturePlotValues(
  const std::vector<PlotJoint> & joints, const std::vector<std::string> & names,
  const std::vector<float> & temperatures);

}  // namespace rabbits_gui

#endif  // RABBITS_GUI__CORE__MOTOR_PLOT_HPP_
