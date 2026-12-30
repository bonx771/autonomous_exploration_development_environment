#include "mission_client.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <ctime>
#include <random>
#include <thread>

#include <QKeySequence>
#include <QWidget>

#include <visualization_msgs/MarkerArray.h>
#include <waypoint_mission/mission_markers.h>

namespace waypoint_rviz_plugin
{
using waypoint_mission::MissionCommand;
using waypoint_mission::MissionStatus;
using waypoint_mission::PlanRoute;

namespace
{
const double kCallTimeout = 3.0;    // s, then the answer is reported as missing
const double kStatusTimeout = 1.5;  // s, the manager publishes at 5 Hz or more
const double kReplanDistance = 1.0;  // m the robot moves before the preview is planned again

std::string newMissionId()
{
  char time_text[32];
  const std::time_t now = std::time(nullptr);
  std::strftime(time_text, sizeof(time_text), "%Y%m%d-%H%M%S", std::localtime(&now));
  char text[64];
  snprintf(text, sizeof(text), "rviz-%s-%08x", time_text, std::random_device{}());
  return text;
}
}

// Shared with the calling thread, which may outlive the client.
struct MissionClient::Call
{
  MissionCommand service;
  ros::WallTime begin = ros::WallTime::now();
  bool answered = false;
  bool reported_late = false;
  std::atomic<bool> done{false};
};

struct MissionClient::RouteCall
{
  PlanRoute service;
  ros::WallTime begin = ros::WallTime::now();
  bool start = false;    // R was pressed: start the mission with the answer
  bool offline = false;  // there is no route planner
  bool answered = false;
  std::atomic<bool> done{false};
};

std::shared_ptr<MissionClient> MissionClient::instance()
{
  static std::weak_ptr<MissionClient> shared;
  std::shared_ptr<MissionClient> client = shared.lock();
  if (!client)
  {
    client.reset(new MissionClient());
    shared = client;
  }
  return client;
}

MissionClient::MissionClient()
{
  status_subscriber_ = nh_.subscribe("/mission/status", 5, &MissionClient::statusCallback, this);
  marker_publisher_ = nh_.advertise<visualization_msgs::MarkerArray>("/mission/markers", 2, true);
  connect(&timer_, SIGNAL(timeout()), this, SLOT(poll()));
  timer_.start(100);
}

MissionClient::~MissionClient()
{
  for (const auto& shortcut : shortcuts_)
    delete shortcut.data();
  // Give running calls a moment to return before the library may be unloaded.
  const ros::WallTime begin = ros::WallTime::now();
  const auto running = [this]() {
    return std::any_of(calls_.begin(), calls_.end(), [](const std::shared_ptr<Call>& c) { return !c->done; }) ||
           std::any_of(route_calls_.begin(), route_calls_.end(),
                       [](const std::shared_ptr<RouteCall>& c) { return !c->done; });
  };
  while (running() && (ros::WallTime::now() - begin).toSec() < 1.0)
    ros::WallDuration(0.02).sleep();
}

void MissionClient::installShortcuts(QWidget* window)
{
  if (!window || !shortcuts_.isEmpty())
    return;
  const auto add = [&](int key, const char* slot) {
    QShortcut* shortcut = new QShortcut(QKeySequence(key), window, nullptr, nullptr, Qt::WindowShortcut);
    shortcut->setAutoRepeat(false);  // a held key counts once
    connect(shortcut, SIGNAL(activated()), this, slot);
    shortcuts_.append(shortcut);
  };
  add(Qt::Key_R, SLOT(startOrResume()));
  add(Qt::Key_P, SLOT(pause()));
  add(Qt::Key_S, SLOT(cancel()));
  add(Qt::Key_C, SLOT(clearDraft()));
  add(Qt::Key_Backspace, SLOT(removeLastWaypoint()));
}

void MissionClient::setNotice(const QString& text)
{
  notice_ = text;
  Q_EMIT changed();
}

bool MissionClient::managerAlive() const
{
  return (ros::WallTime::now() - status_time_).toSec() < kStatusTimeout;
}

bool MissionClient::missionActive() const
{
  return status_.state >= MissionStatus::READY && status_.state <= MissionStatus::STOPPING;
}

void MissionClient::addWaypoint(double x, double y, double z)
{
  geometry_msgs::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  draft_.push_back(p);
  draftChanged();
  setNotice(QString("WP%1 added, ").arg(draft_.size()) +
            (missionActive() ? "kept as a draft for the next mission" : "press R to start"));
}

void MissionClient::removeLastWaypoint()
{
  if (draft_.empty())
    return;
  draft_.pop_back();
  draftChanged();
  setNotice("Last draft waypoint removed");
}

void MissionClient::clearDraft()
{
  if (draft_.empty())
    return;
  draft_.clear();
  draftChanged();
  setNotice("Draft cleared");
}

void MissionClient::reuseMission()
{
  if (status_.waypoints.empty())
    return setNotice("There is no earlier mission to reuse");
  // Without the via points: the way there may be another one now.
  draft_.clear();
  for (size_t i = 0; i < status_.waypoints.size(); ++i)
    if (i >= status_.via.size() || !status_.via[i])
      draft_.push_back(status_.waypoints[i]);
  draftChanged();
  setNotice("Waypoints of the last mission copied, press R to start");
}

void MissionClient::startOrResume()
{
  if (managerAlive() && status_.state == MissionStatus::PAUSED)
    resume();
  else
    start();
}

void MissionClient::start()
{
  if (!managerAlive())
    return setNotice("Mission manager is offline, nothing was sent");
  if (missionActive())
    return setNotice(QString("Mission is already %1").arg(QString::fromStdString(status_.state_name)));
  const bool waiting = std::any_of(calls_.begin(), calls_.end(), [](const std::shared_ptr<Call>& c) {
    return c->service.request.command == MissionCommand::Request::START && !c->reported_late;
  });
  const bool planning = std::any_of(route_calls_.begin(), route_calls_.end(),
                                    [](const std::shared_ptr<RouteCall>& c) { return c->start; });
  if (waiting || planning)
    return;  // R pressed again before the answer arrived
  if (draft_.empty())
    return setNotice("Add waypoints first (W, then left click)");
  if (startPending() && start_draft_ == draft_)
    return send(MissionCommand::Request::START, start_id_, 1);
  geometry_msgs::Point origin;
  if (!routeOrigin(&origin))
    return setNotice("The position of the robot is unknown, nothing was sent");
  // Planned again from where the robot stands now. finishRoute() starts.
  setNotice("Planning the route ...");
  requestRoute(origin, true);
}

void MissionClient::resume()
{
  if (!managerAlive())
    return setNotice("Mission manager is offline, nothing was sent");
  if (status_.state != MissionStatus::PAUSED)
    return setNotice("There is no paused mission");
  send(MissionCommand::Request::RESUME, status_.mission_id, status_.last_sequence + 1);
}

// Pause and cancel are sent whatever the display believes: they only ever stop
// the robot, and the last status may be old.
void MissionClient::pause()
{
  if (withdrawStart() && !startPending() && !missionActive())
    return setNotice("Start withdrawn");
  const std::string id = startPending() && !missionActive() ? start_id_ : status_.mission_id;
  if (id.empty())
    return setNotice("There is no mission");
  send(MissionCommand::Request::PAUSE, id, status_.last_sequence + 1);
}

void MissionClient::cancel()
{
  if (withdrawStart() && !startPending() && !missionActive())
    return setNotice("Start withdrawn");
  if (!startPending() && status_.mission_id.empty())
    return setNotice("There is no mission");
  if (startPending() && start_id_ != status_.mission_id)
  {
    // The manager refuses a START that arrives after its CANCEL, so forget it.
    send(MissionCommand::Request::CANCEL, start_id_, 2);
    start_id_.clear();
    if (!missionActive())
      return;
  }
  send(MissionCommand::Request::CANCEL, status_.mission_id, status_.last_sequence + 1);
}

void MissionClient::send(uint8_t command, const std::string& mission_id, uint32_t sequence)
{
  auto call = std::make_shared<Call>();
  auto& request = call->service.request;
  request.command = command;
  request.mission_id = mission_id;
  request.sequence = sequence;
  request.header.stamp = ros::Time::now();
  request.header.frame_id = status_.header.frame_id;
  request.map_id = status_.map_id;
  if (command == MissionCommand::Request::START)
  {
    request.waypoints = start_waypoints_;
    request.via = start_via_;
  }
  calls_.push_back(call);
  setNotice("Waiting for the mission manager ...");
  // A service call blocks for as long as the server hangs: never do it here.
  std::thread([call]() {
    call->answered = ros::service::call("/mission/command", call->service);
    call->done = true;
  }).detach();
}

void MissionClient::poll()
{
  const std::vector<std::shared_ptr<Call>> calls = calls_;
  for (const auto& call : calls)
  {
    if (call->done)
    {
      calls_.erase(std::find(calls_.begin(), calls_.end(), call));
      finish(*call);
    }
    else if (!call->reported_late && (ros::WallTime::now() - call->begin).toSec() > kCallTimeout)
    {
      call->reported_late = true;
      setNotice("Mission manager does not answer. The robot is locked without its heartbeat.");
    }
  }
  const std::vector<std::shared_ptr<RouteCall>> route_calls = route_calls_;
  for (const auto& call : route_calls)
  {
    if (call->done)
    {
      route_calls_.erase(std::find(route_calls_.begin(), route_calls_.end(), call));
      finishRoute(*call);
    }
    else if (call->start && (ros::WallTime::now() - call->begin).toSec() > kCallTimeout)
    {
      call->start = false;  // nobody expects the robot to start with a late answer
      setNotice("NOT STARTED: the route planner does not answer");
    }
  }
  updateRoute();
  if (missionActive() != drawn_active_)
    publishDraft();
  Q_EMIT changed();  // also keeps the online/offline display current
}

void MissionClient::finish(const Call& call)
{
  const auto& request = call.service.request;
  const auto& response = call.service.response;
  if (!call.answered)
    return setNotice("Mission manager did not answer");
  if (request.command == MissionCommand::Request::START && request.mission_id == start_id_)
  {
    if (response.accepted)
      startAccepted();
    else
      start_id_.clear();  // a corrected START is a new request
  }
  setNotice(QString("%1: %2").arg(response.accepted ? "OK" : "REJECTED").arg(QString::fromStdString(response.message)));
}

// The waypoints now belong to the mission. Points added since stay a draft.
void MissionClient::startAccepted()
{
  if (draft_.size() >= start_draft_.size() && std::equal(start_draft_.begin(), start_draft_.end(), draft_.begin()))
    draft_.erase(draft_.begin(), draft_.begin() + start_draft_.size());
  start_id_.clear();
  draftChanged();
}

void MissionClient::draftChanged()
{
  route_ = draft_;
  route_via_.assign(draft_.size(), 0);
  route_known_ = false;
  failed_goal_ = -1;
  route_requested_ = false;
  publishDraft();
  updateRoute();
}

// Where the draft begins: at the robot, or where the running mission ends.
bool MissionClient::routeOrigin(geometry_msgs::Point* origin) const
{
  if (!managerAlive())
    return false;
  if (missionActive() && !status_.waypoints.empty())
    *origin = status_.waypoints.back();
  else if (status_.robot_position_valid)
    *origin = status_.robot_position;
  else
    return false;
  return true;
}

// Keeps the preview up to date.
void MissionClient::updateRoute()
{
  geometry_msgs::Point origin;
  if (draft_.empty() || !routeOrigin(&origin))
    return;
  if (!route_requested_ || std::hypot(origin.x - route_origin_.x, origin.y - route_origin_.y) > kReplanDistance)
    requestRoute(origin, false);
}

void MissionClient::requestRoute(const geometry_msgs::Point& origin, bool start)
{
  auto call = std::make_shared<RouteCall>();
  call->start = start;
  auto& request = call->service.request;
  request.header.stamp = ros::Time::now();
  request.header.frame_id = status_.header.frame_id;
  request.start = origin;
  request.goals = draft_;
  route_calls_.push_back(call);
  route_requested_ = true;
  route_origin_ = origin;
  std::thread([call]() {
    call->offline = !ros::service::exists("/mission/plan_route", false);
    if (!call->offline)
      call->answered = ros::service::call("/mission/plan_route", call->service);
    call->done = true;
  }).detach();
}

void MissionClient::finishRoute(const RouteCall& call)
{
  const auto& request = call.service.request;
  const auto& response = call.service.response;
  const bool found = call.offline || (call.answered && response.success);
  const std::vector<geometry_msgs::Point>& points = found && !call.offline ? response.waypoints : request.goals;
  const std::vector<uint8_t> via = found && !call.offline ? response.via : std::vector<uint8_t>(points.size(), 0);
  // Without a 2D map the robot heads straight for each waypoint, as localPlanner always does.
  const QString text = call.offline ? QString("No route planner, straight lines to the waypoints")
                       : call.answered ? QString::fromStdString(response.message)
                                       : QString("Route planner did not answer");
  if (request.goals == draft_)  // else the answer for the changed draft is on its way
  {
    route_ = points;
    route_via_ = via;
    route_known_ = found;
    failed_goal_ = call.answered && !found ? response.failed_goal : -1;
    route_origin_ = request.start;
    publishDraft();
    if (!call.start)
      setNotice(!found ? "NO ROUTE: " + text : missionActive() ? "Next mission: " + text : text + ", press R to start");
  }
  if (!call.start)
    return;
  if (!found)
    return setNotice("NOT STARTED: " + text);
  start_id_ = newMissionId();
  start_draft_ = request.goals;
  start_waypoints_ = points;
  start_via_ = via;
  send(MissionCommand::Request::START, start_id_, 1);
}

// R was pressed, but the route is still being planned. True: there was one.
bool MissionClient::withdrawStart()
{
  bool withdrawn = false;
  for (const auto& call : route_calls_)
  {
    withdrawn = withdrawn || call->start;
    call->start = false;
  }
  return withdrawn;
}

void MissionClient::statusCallback(const waypoint_mission::MissionStatusConstPtr& status)
{
  status_ = *status;
  status_time_ = ros::WallTime::now();
  // Confirms a START whose answer was lost.
  if (startPending() && status_.mission_id == start_id_)
    startAccepted();
}

void MissionClient::publishDraft()
{
  drawn_active_ = missionActive();
  std::vector<std_msgs::ColorRGBA> colors(route_.size(), waypoint_mission::pendingColor());
  if (failed_goal_ >= 0 && failed_goal_ < static_cast<int>(colors.size()))
    colors[failed_goal_] = waypoint_mission::faultColor();
  std::vector<geometry_msgs::Point> line;
  if (route_known_)
  {
    line.push_back(route_origin_);
    line.insert(line.end(), route_.begin(), route_.end());
  }
  const std::string frame = status_.header.frame_id.empty() ? "map" : status_.header.frame_id;
  marker_publisher_.publish(waypoint_mission::waypointMarkers("draft", frame, route_, route_via_, colors, line,
                                                              drawn_active_ ? " (draft)" : "", drawn_points_));
  drawn_points_ = route_.size();
}
}
