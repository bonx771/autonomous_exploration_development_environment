#pragma once
// Waypoint mission state machine. ROS free, so that every transition can be
// unit tested; waypointMissionManager.cpp connects it to topics and services.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

namespace waypoint_mission {

struct Waypoint {
  double x, y, z;
  bool via = false;  // only leads around a wall, passing it is enough
  bool operator==(const Waypoint& o) const { return x == o.x && y == o.y && z == o.z && via == o.via; }
};

// Values of MissionStatus.msg and MissionCommand.srv.
enum class State : uint8_t { IDLE, READY, RUNNING, PAUSED, STOPPING, COMPLETED, CANCELLED, FAULT };
enum CommandType : uint8_t { START = 1, PAUSE = 2, RESUME = 3, CANCEL = 4 };

inline const char* stateName(State s) {
  static const char* const names[] = {"IDLE", "READY", "RUNNING", "PAUSED",
                                      "STOPPING", "COMPLETED", "CANCELLED", "FAULT"};
  return names[static_cast<int>(s)];
}

struct Config {
  std::string frame_id = "map", map_id = "campus_warthog";
  double intermediate_radius = 0.7, final_radius = 0.4;  // m
  double via_pass_radius = 3.0;   // m, a via point also counts once the robot is past it
  int max_waypoints = 100;
  double data_timeout = 0.5;      // s, odometry, planner report and bridge state
  double switch_grace = 1.0;      // s to keep following the path to the previous waypoint
  double ready_timeout = 10.0;    // s in READY before falling back to PAUSED
  double fault_timeout = 3.0;     // s without valid data while RUNNING before FAULT
  double command_max_age = 5.0;   // s, a START or RESUME stuck in a link must not start the robot
  double max_pose_jump = 1.0;     // m between two poses, more means localization was lost
  double stopped_speed = 0.05;    // m/s and rad/s
  double stopped_time = 0.3;      // s below stopped_speed before COMPLETED
};

struct Command {
  uint8_t type = 0;
  std::string mission_id;
  uint32_t sequence = 0;
  double stamp = 0;               // 0: unknown
  std::string frame_id, map_id;
  std::vector<Waypoint> waypoints;
};

struct Reply {
  bool accepted;
  std::string message;
};

struct PlanInfo {
  uint64_t goal_token = 0;        // which waypoint the path was planned for
  bool autonomy = false, footprint_active = false, data_fresh = false, path_found = false;
  std::string state;
};

struct GateInfo {
  bool enabled = false, locked = true, emergency_stop = true;
};

class MissionCore {
 public:
  MissionCore(const Config& config, double now) : config_(config), start_time_(now) {}

  // Position of the control centre in the mission frame.
  void odometry(double x, double y, double v, double w, double now) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(v) || !std::isfinite(w)) return;
    if (have_pose_ && (state_ == State::READY || state_ == State::RUNNING)) {
      const double jump = std::hypot(x - x_, y - y_);
      // The robot may have rolled on during a gap, 2 m/s is well above its limit.
      if (jump > config_.max_pose_jump + 2.0*std::fabs(now - pose_time_))
        enter(State::FAULT, "localization jumped by " + number(jump) + " m", now);
    }
    x_ = x; y_ = y;
    pose_time_ = now;
    have_pose_ = true;
    if (std::fabs(v) > config_.stopped_speed || std::fabs(w) > config_.stopped_speed) moving_time_ = now;
  }
  void plan(const PlanInfo& plan, double now) { plan_ = plan; plan_time_ = now; }
  void gate(const GateInfo& gate, double now) { gate_ = gate; gate_time_ = now; }

  Reply command(const Command& c, double now) {
    if (!validId(c.mission_id)) return {false, "mission_id must have 1..64 characters out of A-Z a-z 0-9 _ . : -"};
    switch (c.type) {
      case START: return start(c, now);
      case PAUSE: return pause(c, now);
      case RESUME: return resume(c, now);
      case CANCEL: return cancel(c, now);
    }
    return {false, "unknown command " + std::to_string(c.type)};
  }

  // Call at a fixed rate. This is the only place that ever permits motion.
  void update(double now) {
    if (state_ == State::READY || state_ == State::RUNNING) {
      const std::string stop = operatorStop(now);
      if (!stop.empty()) enter(State::PAUSED, stop, now);
    }
    switch (state_) {
      case State::READY: updateReady(now); break;
      case State::RUNNING: updateRunning(now); break;
      case State::STOPPING: updateStopping(now); break;
      default: break;
    }
  }

  State state() const { return state_; }
  bool allowed() const { return allowed_; }
  const std::string& message() const { return message_; }
  const std::string& missionId() const { return id_; }
  uint32_t lastSequence() const { return last_sequence_; }
  const std::vector<Waypoint>& waypoints() const { return waypoints_; }
  size_t index() const { return index_; }
  // READY, RUNNING, PAUSED or STOPPING: must end before another START.
  bool active() const { return state_ >= State::READY && state_ <= State::STOPPING; }
  // True while the planner has to work on waypoints()[index()]. The token
  // changes whenever a path planned earlier must not be used any more.
  bool hasGoal() const { return state_ == State::READY || state_ == State::RUNNING; }
  uint64_t goalToken() const { return token_; }
  bool goalConfirmed() const { return plan_.goal_token == token_; }
  bool poseValid(double now) const { return have_pose_ && fresh(pose_time_, now); }
  double distance() const {
    return have_pose_ && index_ < waypoints_.size()
               ? std::hypot(x_ - waypoints_[index_].x, y_ - waypoints_[index_].y) : -1.0;
  }

 private:
  static bool validId(const std::string& id) {
    return !id.empty() && id.size() <= 64 && std::all_of(id.begin(), id.end(), [](unsigned char c) {
      return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
             c == '_' || c == '.' || c == ':' || c == '-';
    });
  }
  static std::string number(double value) {
    char text[32];
    snprintf(text, sizeof(text), "%.2f", value);
    return text;
  }
  bool fresh(double stamp, double now) const { return std::fabs(now - stamp) <= config_.data_timeout; }
  bool used(const std::string& id) const {
    return std::find(used_ids_.begin(), used_ids_.end(), id) != used_ids_.end();
  }
  void markUsed(const std::string& id) {
    used_ids_.push_back(id);
    if (used_ids_.size() > 1000) used_ids_.pop_front();
  }

  void enter(State state, const std::string& message, double now) {
    state_ = state;
    message_ = message;
    state_time_ = now;
    problem_time_ = -1;
    allowed_ = false;
  }
  // after_stop: paths planned for earlier waypoints must not be used any more.
  void newGoal(bool after_stop, double now) {
    token_ = std::max(token_ + 1, static_cast<uint64_t>(std::max(0.0, now)*1e9));
    if (after_stop) first_token_ = token_;
    goal_time_ = now;
  }

  // A person or a lock keeps the robot from moving: continuing afterwards takes
  // an explicit RESUME. Empty: nothing.
  std::string operatorStop(double now) const {
    if (fresh(gate_time_, now)) {
      if (gate_.emergency_stop) return "emergency stop is active";
      if (gate_.locked) return "velocity output is locked by the launch configuration";
      if (!gate_.enabled) return "velocity output is disabled";
    }
    if (fresh(plan_time_, now) && plan_.data_fresh) {
      if (!plan_.autonomy) return "joystick has switched the planner to manual control";
      if (!plan_.footprint_active) return "footprint collision checking is off";
    }
    return "";
  }

  // Missing or unsuitable data. Empty: nothing.
  std::string dataProblem(double now) const {
    if (!fresh(gate_time_, now)) return "velocity bridge does not respond";
    if (!have_pose_ || !fresh(pose_time_, now)) return "no current odometry";
    if (!fresh(plan_time_, now)) return "local planner does not respond";
    if (!plan_.data_fresh) return "local planner: " + plan_.state;
    // Do not stop at every waypoint: the path to the one before is still safe
    // until the planner has taken over the next one.
    const bool switching = plan_.goal_token >= first_token_ && plan_.goal_token < token_ &&
                           now - goal_time_ <= config_.switch_grace;
    if (plan_.goal_token != token_ && !switching) return "local planner has not taken over the current waypoint";
    return "";
  }

  void updateReady(double now) {
    std::string why = dataProblem(now);
    if (why.empty() && !plan_.path_found) why = "no safe path: " + plan_.state;
    if (why.empty()) {
      enter(State::RUNNING, "", now);
      allowed_ = true;
    } else if (std::fabs(now - state_time_) > config_.ready_timeout) {
      // Do not start minutes later, when nobody expects it any more.
      enter(State::PAUSED, "not started: " + why, now);
    } else {
      message_ = "waiting: " + why;
    }
  }

  // Something may stand right on a via point. It has done its job when the robot
  // has crossed the line that halves the corner there.
  bool passedVia() const {
    if (index_ + 1 >= waypoints_.size() || !waypoints_[index_].via || distance() > config_.via_pass_radius) return false;
    const Waypoint& w = waypoints_[index_];
    const Waypoint& next = waypoints_[index_ + 1];
    const double ax = w.x - (index_ ? waypoints_[index_ - 1].x : start_x_);
    const double ay = w.y - (index_ ? waypoints_[index_ - 1].y : start_y_);
    const double bx = next.x - w.x, by = next.y - w.y;
    const double a = std::hypot(ax, ay), b = std::hypot(bx, by);
    if (a < 1e-6 || b < 1e-6) return false;
    return (x_ - w.x)*(ax/a + bx/b) + (y_ - w.y)*(ay/a + by/b) > 0;
  }

  void updateRunning(double now) {
    if (poseValid(now)) {
      const bool last = index_ + 1 == waypoints_.size();
      if (distance() <= (last ? config_.final_radius : config_.intermediate_radius) || passedVia()) {
        ++index_;
        if (last) {
          moving_time_ = now;
          enter(State::STOPPING, "last waypoint reached", now);
          return;
        }
        newGoal(false, now);
      }
    }
    const std::string why = dataProblem(now);
    allowed_ = why.empty();
    if (allowed_) {
      problem_time_ = -1;
      // Blocked is not a fault: the planner keeps looking for a way around.
      message_ = plan_.path_found ? "" : "waiting: no safe path: " + plan_.state;
      return;
    }
    if (problem_time_ < 0) problem_time_ = now;
    if (std::fabs(now - problem_time_) > config_.fault_timeout) enter(State::FAULT, why, now);
    else message_ = "holding: " + why;
  }

  void updateStopping(double now) {
    if (poseValid(now)) {
      problem_time_ = -1;
      if (now - moving_time_ >= config_.stopped_time) enter(State::COMPLETED, "all waypoints reached", now);
      return;
    }
    if (problem_time_ < 0) problem_time_ = now;
    if (std::fabs(now - problem_time_) > config_.fault_timeout) enter(State::FAULT, "no current odometry", now);
  }

  // Why the robot must not be started now. Empty: nothing.
  std::string startBlocker(const Command& c, double now) const {
    if (c.stamp > 0 && std::fabs(now - c.stamp) > config_.command_max_age)
      return "command is " + number(now - c.stamp) + " s old, check the link and the clocks";
    if (c.stamp > 0 && c.stamp < start_time_) return "command was issued before the mission manager started";
    if (!fresh(gate_time_, now)) return "velocity bridge does not respond";
    return operatorStop(now);
  }

  Reply start(const Command& c, double now) {
    if (c.mission_id == id_) {
      if (c.waypoints != waypoints_) return {false, "mission_id already belongs to another waypoint list"};
      // A repeated request after a lost reply must not restart the mission.
      if (active()) return {true, std::string("already received, mission is ") + stateName(state_)};
      return {false, std::string("mission already ended as ") + stateName(state_) + ", use a new mission_id"};
    }
    if (used(c.mission_id)) return {false, "mission_id was used or cancelled before, use a new one"};
    if (active()) return {false, "mission " + id_ + " is " + stateName(state_) + ", cancel it first"};
    if (c.frame_id != config_.frame_id) return {false, "frame_id is '" + c.frame_id + "', expected '" + config_.frame_id + "'"};
    if (c.map_id != config_.map_id) return {false, "map_id is '" + c.map_id + "', expected '" + config_.map_id + "'"};
    if (c.waypoints.empty()) return {false, "waypoint list is empty"};
    if (c.waypoints.size() > static_cast<size_t>(std::max(0, config_.max_waypoints)))
      return {false, "more than " + std::to_string(config_.max_waypoints) + " waypoints"};
    for (size_t i = 0; i < c.waypoints.size(); ++i) {
      const Waypoint& w = c.waypoints[i];
      if (!std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z))
        return {false, "waypoint " + std::to_string(i + 1) + " is not finite"};
    }
    const std::string blocker = startBlocker(c, now);
    if (!blocker.empty()) return {false, blocker};

    id_ = c.mission_id;
    markUsed(id_);
    waypoints_ = c.waypoints;
    index_ = 0;
    start_x_ = x_; start_y_ = y_;
    last_sequence_ = c.sequence;
    last_command_ = START;
    newGoal(true, now);
    enter(State::READY, "waiting for a path", now);
    return {true, "mission accepted with " + std::to_string(waypoints_.size()) + " waypoints"};
  }

  // PAUSE and CANCEL only ever stop the robot, so an old sequence is no reason
  // to refuse them.
  Reply pause(const Command& c, double now) {
    if (c.mission_id != id_) return wrongMission();
    if (state_ != State::READY && state_ != State::RUNNING && state_ != State::PAUSED)
      return {false, std::string("cannot pause, mission is ") + stateName(state_)};
    noteStopCommand(c);
    if (state_ == State::PAUSED) return {true, "already paused"};
    enter(State::PAUSED, "paused by command", now);
    return {true, "paused"};
  }

  Reply cancel(const Command& c, double now) {
    if (c.mission_id != id_) {
      // The START of that mission may still be on its way: refuse it later.
      if (!used(c.mission_id)) markUsed(c.mission_id);
      return wrongMission();
    }
    if (!active() && state_ != State::CANCELLED)
      return {false, std::string("mission already ended as ") + stateName(state_)};
    noteStopCommand(c);
    if (state_ == State::CANCELLED) return {true, "already cancelled"};
    enter(State::CANCELLED, "cancelled by command", now);
    return {true, "cancelled"};
  }

  Reply resume(const Command& c, double now) {
    if (c.mission_id != id_) return wrongMission();
    const bool repeated = c.sequence == last_sequence_ && last_command_ == RESUME;
    if (repeated && (state_ == State::READY || state_ == State::RUNNING))
      return {true, std::string("already received, mission is ") + stateName(state_)};
    // A late copy of an old RESUME must not undo a newer PAUSE.
    if (c.sequence <= last_sequence_)
      return {false, "sequence " + std::to_string(c.sequence) + " is not newer than " + std::to_string(last_sequence_)};
    if (state_ == State::READY || state_ == State::RUNNING) {
      last_sequence_ = c.sequence;
      last_command_ = RESUME;
      return {true, std::string("mission is already ") + stateName(state_)};
    }
    if (state_ != State::PAUSED) return {false, std::string("cannot resume, mission is ") + stateName(state_)};
    const std::string blocker = startBlocker(c, now);
    if (!blocker.empty()) return {false, blocker};
    last_sequence_ = c.sequence;
    last_command_ = RESUME;
    newGoal(true, now);
    enter(State::READY, "waiting for a path", now);
    return {true, "resuming, " + std::to_string(index_) + " of " + std::to_string(waypoints_.size()) + " waypoints reached"};
  }

  Reply wrongMission() const {
    return {false, id_.empty() ? "there is no mission" : "mission_id does not match the current mission " + id_};
  }
  void noteStopCommand(const Command& c) {
    if (c.sequence > last_sequence_) last_sequence_ = c.sequence;
    last_command_ = c.type;
  }

  Config config_;
  double start_time_;

  State state_ = State::IDLE;
  bool allowed_ = false;
  std::string message_ = "no mission";
  double state_time_ = 0;
  double problem_time_ = -1;      // when data went missing, -1: all good

  std::string id_;
  std::vector<Waypoint> waypoints_;
  size_t index_ = 0;
  uint32_t last_sequence_ = 0;
  uint8_t last_command_ = 0;
  std::deque<std::string> used_ids_;
  uint64_t token_ = 0, first_token_ = 0;
  double goal_time_ = 0;

  double x_ = 0, y_ = 0;
  double start_x_ = 0, start_y_ = 0;
  bool have_pose_ = false;
  double pose_time_ = -1e9, plan_time_ = -1e9, gate_time_ = -1e9, moving_time_ = 0;
  PlanInfo plan_;
  GateInfo gate_;
};

}  // namespace waypoint_mission
