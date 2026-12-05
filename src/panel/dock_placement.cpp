#include "rabbits_gui/panel/dock_placement.hpp"

#include <QDockWidget>
#include <QMainWindow>

namespace rabbits_gui
{

void PlaceDockAtBottom(QWidget * panel)
{
  QDockWidget * dock = nullptr;
  for (QWidget * widget = panel->parentWidget(); widget != nullptr;
    widget = widget->parentWidget())
  {
    if (dock == nullptr) {
      dock = qobject_cast<QDockWidget *>(widget);
      continue;
    }
    auto * window = qobject_cast<QMainWindow *>(widget);
    if (window != nullptr) {
      window->addDockWidget(Qt::BottomDockWidgetArea, dock);
      return;
    }
  }
}

}  // namespace rabbits_gui
