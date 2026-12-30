#include "mission_panel.h"

#include <QGridLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

#include <rviz/visualization_manager.h>
#include <rviz/window_manager_interface.h>
#include <waypoint_mission/mission_markers.h>

namespace waypoint_rviz_plugin
{
using waypoint_mission::MissionStatus;

MissionPanel::MissionPanel(QWidget* parent) : rviz::Panel(parent), client_(MissionClient::instance())
{
  QVBoxLayout* layout = new QVBoxLayout(this);
  state_ = new QLabel;
  state_->setStyleSheet("font-weight: bold");
  progress_ = new QLabel;
  message_ = new QLabel;
  message_->setWordWrap(true);
  layout->addWidget(state_);
  layout->addWidget(progress_);
  layout->addWidget(message_);

  table_ = new QTableWidget(0, 4);
  table_->setHorizontalHeaderLabels({"ID", "X", "Y", "Status"});
  table_->verticalHeader()->hide();
  table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  table_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
  table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table_->setSelectionMode(QAbstractItemView::NoSelection);
  table_->setFocusPolicy(Qt::NoFocus);
  layout->addWidget(table_, 1);

  QGridLayout* buttons = new QGridLayout;
  const auto add = [&](const char* text, const char* tip, const char* slot, int row, int column) {
    QPushButton* button = new QPushButton(text);
    button->setToolTip(tip);
    // Without the focus, the space bar cannot press START a second time.
    button->setFocusPolicy(Qt::NoFocus);
    connect(button, SIGNAL(clicked()), client_.get(), slot);
    buttons->addWidget(button, row, column);
    return button;
  };
  start_ = add("Start", "Drive the draft waypoints (R)", SLOT(start()), 0, 0);
  pause_ = add("Pause", "Stop and keep the mission (P)", SLOT(pause()), 0, 1);
  resume_ = add("Resume", "Continue at the current waypoint (R)", SLOT(resume()), 0, 2);
  cancel_ = add("Cancel", "Stop and give up the mission (S)", SLOT(cancel()), 1, 0);
  clear_ = add("Clear", "Remove all draft waypoints (C), the last one: Backspace", SLOT(clearDraft()), 1, 1);
  reuse_ = add("Reuse", "Copy the last mission into the draft", SLOT(reuseMission()), 1, 2);
  layout->addLayout(buttons);

  notice_ = new QLabel;
  notice_->setWordWrap(true);
  layout->addWidget(notice_);

  connect(client_.get(), SIGNAL(changed()), this, SLOT(refresh()));
  refresh();
}

void MissionPanel::onInitialize()
{
  if (vis_manager_->getWindowManager())
    client_->installShortcuts(vis_manager_->getWindowManager()->getParentWindow());
}

void MissionPanel::refresh()
{
  const MissionStatus& status = client_->status();
  const bool alive = client_->managerAlive();
  const bool active = client_->missionActive();
  const auto& draft = client_->route();
  const std::vector<std::string> names = waypoint_mission::waypointNames(status.via);
  const std::vector<std::string> draft_names = waypoint_mission::waypointNames(client_->routeVia());

  const bool bad = !alive || status.state == MissionStatus::FAULT;
  state_->setText("State: " + (alive ? QString::fromStdString(status.state_name) : QString("mission manager offline")));
  state_->setStyleSheet(bad ? "font-weight: bold; color: red" : "font-weight: bold");
  QString progress = QString("Progress: %1/%2").arg(status.current_waypoint).arg(status.waypoints.size());
  if (alive && active && status.distance_to_waypoint >= 0 && status.current_waypoint < names.size())
    progress += QString(", %1 m to %2").arg(status.distance_to_waypoint, 0, 'f', 1)
                    .arg(QString::fromStdString(names[status.current_waypoint]));
  progress_->setText(progress);
  message_->setText(QString::fromStdString(status.message));
  notice_->setText(client_->notice());

  // A finished mission makes room for the next draft.
  const size_t mission_rows = active || draft.empty() ? status.waypoints.size() : 0;
  table_->setRowCount(static_cast<int>(mission_rows + draft.size()));
  const auto setCell = [&](int row, int column, const QString& text) {
    QTableWidgetItem* item = table_->item(row, column);
    if (!item)
      table_->setItem(row, column, item = new QTableWidgetItem);
    if (item->text() != text)
      item->setText(text);
  };
  for (int row = 0; row < table_->rowCount(); ++row)
  {
    const size_t i = static_cast<size_t>(row);
    const bool is_draft = i >= mission_rows;
    const geometry_msgs::Point& p = is_draft ? draft[i - mission_rows] : status.waypoints[i];
    setCell(row, 0, QString::fromStdString(is_draft ? draft_names[i - mission_rows] : names[i]));
    setCell(row, 1, QString::number(p.x, 'f', 2));
    setCell(row, 2, QString::number(p.y, 'f', 2));
    setCell(row, 3, is_draft ? client_->routeVia()[i - mission_rows] ? "Around wall" : "Draft"
                    : i < status.current_waypoint ? "Completed"
                    : i > status.current_waypoint ? "Pending"
                    : status.state == MissionStatus::FAULT ? "Fault"
                    : active ? "Active" : "Pending");
  }

  start_->setEnabled(alive && !active && !draft.empty());
  resume_->setEnabled(alive && status.state == MissionStatus::PAUSED);
  pause_->setEnabled(status.state == MissionStatus::READY || status.state == MissionStatus::RUNNING);
  cancel_->setEnabled(active);
  clear_->setEnabled(!draft.empty());
  reuse_->setEnabled(!active && !status.waypoints.empty());
}
}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(waypoint_rviz_plugin::MissionPanel, rviz::Panel)
