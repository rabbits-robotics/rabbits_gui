#include "rabbits_gui/core/motor_plot.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace rabbits_gui
{

std::vector<PlotValue> EffortPlotValues(
  const std::vector<PlotJoint> & joints, const std::vector<std::string> & names,
  const std::vector<double> & efforts)
{
  std::vector<PlotValue> values;
  for (const PlotJoint & joint : joints) {
    const auto it = std::find(names.begin(), names.end(), joint.joint);
    if (it == names.end()) {
      continue;
    }
    const size_t index = static_cast<size_t>(it - names.begin());
    if (index >= efforts.size() || std::isnan(efforts[index])) {
      continue;
    }
    values.push_back({joint.short_name, static_cast<float>(std::abs(efforts[index]))});
  }
  return values;
}

std::vector<PlotValue> TemperaturePlotValues(
  const std::vector<PlotJoint> & joints, const std::vector<std::string> & names,
  const std::vector<float> & temperatures)
{
  std::vector<PlotValue> values;
  for (const PlotJoint & joint : joints) {
    const auto it = std::find(names.begin(), names.end(), joint.joint);
    if (it == names.end()) {
      continue;
    }
    const size_t index = static_cast<size_t>(it - names.begin());
    if (index >= temperatures.size() || std::isnan(temperatures[index])) {
      continue;
    }
    values.push_back({joint.short_name, temperatures[index]});
  }
  return values;
}

}  // namespace rabbits_gui
