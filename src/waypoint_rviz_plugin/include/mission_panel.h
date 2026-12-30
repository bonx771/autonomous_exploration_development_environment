#ifndef WAYPOINT_RVIZ_PLUGIN_MISSION_PANEL_H
#define WAYPOINT_RVIZ_PLUGIN_MISSION_PANEL_H

#ifndef Q_MOC_RUN
#include <memory>
#include <rviz/panel.h>
#include "mission_client.h"
#endif

class QLabel;
class QPushButton;
class QTableWidget;

namespace waypoint_rviz_plugin
{
// Waypoint table, progress and buttons. Holds no waypoints of its own, all data
// comes from the MissionClient shared with WaypointTool.
class MissionPanel : public rviz::Panel
{
  Q_OBJECT
public:
  explicit MissionPanel(QWidget* parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void refresh();

private:
  std::shared_ptr<MissionClient> client_;
  QLabel* state_;
  QLabel* progress_;
  QLabel* message_;
  QLabel* notice_;
  QTableWidget* table_;
  QPushButton* start_;
  QPushButton* pause_;
  QPushButton* resume_;
  QPushButton* cancel_;
  QPushButton* clear_;
  QPushButton* reuse_;
};
}

#endif  // WAYPOINT_RVIZ_PLUGIN_MISSION_PANEL_H
