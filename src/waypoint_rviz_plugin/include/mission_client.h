#ifndef WAYPOINT_RVIZ_PLUGIN_MISSION_CLIENT_H
#define WAYPOINT_RVIZ_PLUGIN_MISSION_CLIENT_H

#ifndef Q_MOC_RUN
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/Point.h>
#include <ros/ros.h>
#include <waypoint_mission/MissionCommand.h>
#include <waypoint_mission/MissionStatus.h>
#include <waypoint_mission/PlanRoute.h>
#endif

#include <QList>
#include <QObject>
#include <QPointer>
#include <QShortcut>
#include <QString>
#include <QTimer>

namespace waypoint_rviz_plugin
{
// The one draft waypoint list of this RViz, the route planned for it, and its
// link to the mission manager. WaypointTool and MissionPanel share the same
// instance. Lives in the GUI thread; only the service calls themselves run in
// threads of their own.
class MissionClient : public QObject
{
  Q_OBJECT
public:
  static std::shared_ptr<MissionClient> instance();
  ~MissionClient() override;

  // Keys R, P, S, C and Backspace, for the whole window whatever tool is
  // active. Qt does not trigger them while a text field is being edited.
  void installShortcuts(QWidget* window);

  void addWaypoint(double x, double y, double z);
  const std::vector<geometry_msgs::Point>& draft() const { return draft_; }
  // The draft with the via points around the walls, as far as they are known.
  const std::vector<geometry_msgs::Point>& route() const { return route_; }
  const std::vector<uint8_t>& routeVia() const { return route_via_; }

  bool managerAlive() const;
  bool missionActive() const;  // READY, RUNNING, PAUSED or STOPPING
  const waypoint_mission::MissionStatus& status() const { return status_; }
  // Result of the last action, or why it was refused.
  const QString& notice() const { return notice_; }
  void setNotice(const QString& text);

public Q_SLOTS:
  void removeLastWaypoint();
  void clearDraft();
  void reuseMission();     // copies the waypoints of the last mission into the draft
  void startOrResume();    // key R
  void start();
  void resume();
  void pause();
  void cancel();

Q_SIGNALS:
  void changed();

private Q_SLOTS:
  void poll();

private:
  struct Call;
  struct RouteCall;

  MissionClient();
  void statusCallback(const waypoint_mission::MissionStatusConstPtr& status);
  void send(uint8_t command, const std::string& mission_id, uint32_t sequence);
  void finish(const Call& call);
  void startAccepted();
  void draftChanged();
  bool routeOrigin(geometry_msgs::Point* origin) const;
  void updateRoute();
  void requestRoute(const geometry_msgs::Point& origin, bool start);
  void finishRoute(const RouteCall& call);
  bool withdrawStart();
  void publishDraft();
  bool startPending() const { return !start_id_.empty(); }

  ros::NodeHandle nh_;
  ros::Subscriber status_subscriber_;
  ros::Publisher marker_publisher_;
  waypoint_mission::MissionStatus status_;
  ros::WallTime status_time_;
  QString notice_;

  std::vector<geometry_msgs::Point> draft_;
  size_t drawn_points_ = 0;
  bool drawn_active_ = false;

  std::vector<geometry_msgs::Point> route_;
  std::vector<uint8_t> route_via_;
  bool route_known_ = false;             // else route_ is just the draft
  int failed_goal_ = -1;                 // draft waypoint that cannot be reached
  bool route_requested_ = false;         // for this draft, from route_origin_
  geometry_msgs::Point route_origin_;
  std::vector<std::shared_ptr<RouteCall>> route_calls_;

  // The START without a confirmed answer. Sent again under the same mission_id
  // as long as the draft is unchanged, so it can never start a second run.
  std::string start_id_;
  std::vector<geometry_msgs::Point> start_draft_, start_waypoints_;
  std::vector<uint8_t> start_via_;

  std::vector<std::shared_ptr<Call>> calls_;
  QTimer timer_;
  QList<QPointer<QShortcut>> shortcuts_;
};
}

#endif  // WAYPOINT_RVIZ_PLUGIN_MISSION_CLIENT_H
