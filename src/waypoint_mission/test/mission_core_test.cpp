#include <gtest/gtest.h>
#include <cmath>
#include <functional>
#include <limits>
#include <waypoint_mission/mission_core.h>

using namespace waypoint_mission;

// Runs the state machine against an ideal bridge and planner in 0.1 s steps.
struct Rig {
  Config config;
  double now = 100.0;
  MissionCore core{config, 100.0};
  double x = 0, y = 0, v = 0;
  bool odometry = true, planner = true, bridge = true;
  bool follow_goal = true;  // the planner takes over the published waypoint
  PlanInfo plan;
  GateInfo gate;

  Rig() {
    plan.autonomy = plan.footprint_active = plan.data_fresh = plan.path_found = true;
    plan.state = "SAFE";
    gate.enabled = true;
    gate.locked = gate.emergency_stop = false;
    step(2);
  }
  void step(int n = 1) {
    for (int i = 0; i < n; ++i) {
      now += 0.1;
      if (odometry) core.odometry(x, y, v, 0, now);
      if (bridge) core.gate(gate, now);
      if (planner) core.plan(plan, now);
      core.update(now);
      if (follow_goal && core.hasGoal()) plan.goal_token = core.goalToken();
    }
  }
  Command make(uint8_t type, const std::string& id, uint32_t sequence) {
    Command c;
    c.type = type; c.mission_id = id; c.sequence = sequence; c.stamp = now;
    c.frame_id = config.frame_id; c.map_id = config.map_id;
    return c;
  }
  Command startCommand(const std::string& id = "m1") {
    Command c = make(START, id, 1);
    c.waypoints = {{3, 0, 0}, {6, 0, 0}, {9, 0, 0}};
    return c;
  }
  bool send(uint8_t type, uint32_t sequence, const std::string& id = "m1") {
    return core.command(make(type, id, sequence), now).accepted;
  }
  void run() {
    ASSERT_TRUE(core.command(startCommand(), now).accepted);
    step(2);
    ASSERT_EQ(State::RUNNING, core.state());
    ASSERT_TRUE(core.allowed());
  }
  void driveTo(double goal) { drive(&x, goal); }
  void drive(double* axis, double goal) {
    while (std::fabs(goal - *axis) > 1e-6) {
      *axis += std::max(-0.08, std::min(0.08, goal - *axis));
      step();
    }
  }
};

TEST(MissionCore, IdleNeverPermits) {
  Rig r;
  r.step(50);
  EXPECT_EQ(State::IDLE, r.core.state());
  EXPECT_FALSE(r.core.allowed());
  EXPECT_FALSE(r.core.hasGoal());
}

TEST(MissionCore, VisitsWaypointsInOrderAndStops) {
  Rig r;
  r.run();
  r.driveTo(2.2);
  EXPECT_EQ(0u, r.core.index());
  r.driveTo(2.4);  // within 0.7 m of (3, 0)
  EXPECT_EQ(1u, r.core.index());
  EXPECT_TRUE(r.core.allowed()) << "no stop at an intermediate waypoint";
  r.driveTo(5.4);
  EXPECT_EQ(2u, r.core.index());
  r.v = 0.3;
  r.driveTo(8.5);  // 0.5 m: enough for an intermediate waypoint, not for the last one
  EXPECT_EQ(State::RUNNING, r.core.state());
  r.driveTo(8.65);
  EXPECT_EQ(State::STOPPING, r.core.state());
  EXPECT_FALSE(r.core.allowed());
  r.step(20);
  EXPECT_EQ(State::STOPPING, r.core.state()) << "still rolling";
  r.v = 0;
  r.step(5);
  EXPECT_EQ(State::COMPLETED, r.core.state());
  EXPECT_EQ(3u, r.core.index());
  r.x = 3;
  r.step(100);
  EXPECT_EQ(State::COMPLETED, r.core.state());
  EXPECT_FALSE(r.core.allowed());
}

TEST(MissionCore, PermissionWaitsForPathOfThisWaypoint) {
  Rig r;
  r.follow_goal = false;  // fresh, safe paths, but for an older waypoint
  ASSERT_TRUE(r.core.command(r.startCommand(), r.now).accepted);
  r.step(20);
  EXPECT_EQ(State::READY, r.core.state());
  EXPECT_FALSE(r.core.allowed());
  r.follow_goal = true;
  r.step(2);
  EXPECT_TRUE(r.core.allowed());
}

TEST(MissionCore, ReadyGivesUpInsteadOfStartingLate) {
  Rig r;
  r.plan.path_found = false;
  ASSERT_TRUE(r.core.command(r.startCommand(), r.now).accepted);
  r.step(90);
  EXPECT_EQ(State::READY, r.core.state());
  r.step(20);
  EXPECT_EQ(State::PAUSED, r.core.state());
  r.plan.path_found = true;
  r.step(50);
  EXPECT_EQ(State::PAUSED, r.core.state());
  EXPECT_TRUE(r.send(RESUME, 2));
  r.step(2);
  EXPECT_EQ(State::RUNNING, r.core.state());
}

TEST(MissionCore, PauseKeepsProgressResumeNeedsNewPath) {
  Rig r;
  r.run();
  r.driveTo(3);
  ASSERT_EQ(1u, r.core.index());
  EXPECT_TRUE(r.send(PAUSE, 2));
  EXPECT_FALSE(r.core.allowed()) << "at once, not at the next update";
  r.step(100);
  EXPECT_EQ(State::PAUSED, r.core.state());
  EXPECT_EQ(1u, r.core.index());
  r.follow_goal = false;
  const uint64_t before = r.core.goalToken();
  EXPECT_TRUE(r.send(RESUME, 3));
  EXPECT_GT(r.core.goalToken(), before);
  r.step(5);
  EXPECT_FALSE(r.core.allowed()) << "path from before the pause";
  r.follow_goal = true;
  r.step(2);
  EXPECT_TRUE(r.core.allowed());
  EXPECT_EQ(1u, r.core.index());
}

TEST(MissionCore, RepeatedStartDoesNotRestart) {
  Rig r;
  r.run();
  r.driveTo(3);
  const Reply reply = r.core.command(r.startCommand(), r.now);
  EXPECT_TRUE(reply.accepted);
  EXPECT_EQ(1u, r.core.index());
  EXPECT_TRUE(r.core.allowed());
  Command other = r.startCommand();
  other.waypoints.pop_back();
  EXPECT_FALSE(r.core.command(other, r.now).accepted) << "same id, other list";
  EXPECT_FALSE(r.core.command(r.startCommand("m2"), r.now).accepted) << "a running mission is not replaced";
  EXPECT_EQ("m1", r.core.missionId());
  EXPECT_TRUE(r.send(CANCEL, 2));
  EXPECT_FALSE(r.core.command(r.startCommand(), r.now).accepted) << "late copy after the cancel";
  EXPECT_TRUE(r.core.command(r.startCommand("m2"), r.now).accepted);
  EXPECT_TRUE(r.send(CANCEL, 2, "m2"));
  EXPECT_FALSE(r.core.command(r.startCommand(), r.now).accepted) << "late copy of an older mission";
}

TEST(MissionCore, WrongMissionIdHasNoEffect) {
  Rig r;
  r.run();
  EXPECT_FALSE(r.send(PAUSE, 9, "other"));
  EXPECT_FALSE(r.send(CANCEL, 9, "other"));
  EXPECT_TRUE(r.core.allowed());
  EXPECT_TRUE(r.send(PAUSE, 2));
  EXPECT_FALSE(r.send(RESUME, 9, "other"));
  EXPECT_EQ(State::PAUSED, r.core.state());
  // CANCEL overtook its START: the START is refused when it arrives.
  EXPECT_TRUE(r.send(CANCEL, 3));
  EXPECT_FALSE(r.core.command(r.startCommand("other"), r.now).accepted);
}

TEST(MissionCore, OldResumeDoesNotUndoNewerPause) {
  Rig r;
  r.run();
  EXPECT_TRUE(r.send(PAUSE, 2));
  EXPECT_TRUE(r.send(RESUME, 3));
  EXPECT_TRUE(r.send(RESUME, 3)) << "retransmission";
  r.step(2);
  EXPECT_TRUE(r.send(PAUSE, 4));
  EXPECT_FALSE(r.send(RESUME, 3));
  EXPECT_EQ(State::PAUSED, r.core.state());
  EXPECT_TRUE(r.send(RESUME, 5));
  EXPECT_TRUE(r.send(PAUSE, 1)) << "stopping never depends on the sequence";
}

TEST(MissionCore, RejectsBadMissions) {
  Rig r;
  const auto rejected = [&](std::function<void(Command&)> change) {
    Command c = r.startCommand();
    change(c);
    return !r.core.command(c, r.now).accepted && r.core.state() == State::IDLE;
  };
  EXPECT_TRUE(rejected([](Command& c) { c.waypoints.clear(); }));
  EXPECT_TRUE(rejected([](Command& c) { c.waypoints.assign(101, {1, 1, 0}); }));
  EXPECT_TRUE(rejected([](Command& c) { c.waypoints[1].x = std::nan(""); }));
  EXPECT_TRUE(rejected([](Command& c) { c.waypoints[2].y = std::numeric_limits<double>::infinity(); }));
  EXPECT_TRUE(rejected([](Command& c) { c.frame_id = "odom"; }));
  EXPECT_TRUE(rejected([](Command& c) { c.frame_id = ""; }));
  EXPECT_TRUE(rejected([](Command& c) { c.map_id = "other"; }));
  EXPECT_TRUE(rejected([](Command& c) { c.mission_id = ""; }));
  EXPECT_TRUE(rejected([](Command& c) { c.mission_id = "a b"; }));
  EXPECT_TRUE(rejected([](Command& c) { c.mission_id = std::string(65, 'a'); }));
  EXPECT_TRUE(rejected([](Command& c) { c.type = 9; }));
  EXPECT_TRUE(rejected([](Command& c) { c.stamp -= 10; })) << "stuck in a link";
  EXPECT_TRUE(rejected([](Command& c) { c.stamp += 10; }));
  EXPECT_TRUE(rejected([](Command& c) { c.stamp = 99.9; })) << "issued before the manager started";
  EXPECT_TRUE(r.core.command(r.startCommand(), r.now).accepted);
}

TEST(MissionCore, EmergencyStopNeedsExplicitResume) {
  Rig r;
  r.gate.emergency_stop = true;
  r.step();
  EXPECT_FALSE(r.core.command(r.startCommand(), r.now).accepted);
  r.gate.emergency_stop = false;
  r.step();
  r.run();
  r.gate.emergency_stop = true;
  r.step();
  EXPECT_EQ(State::PAUSED, r.core.state());
  EXPECT_FALSE(r.send(RESUME, 2));
  r.gate.emergency_stop = false;
  r.step(100);
  EXPECT_EQ(State::PAUSED, r.core.state()) << "releasing the stop does not start the robot";
  EXPECT_TRUE(r.send(RESUME, 3));
}

TEST(MissionCore, OperatorLocksPause) {
  for (int kind = 0; kind < 4; ++kind) {
    Rig r;
    r.run();
    if (kind == 0) r.gate.enabled = false;
    if (kind == 1) r.gate.locked = true;
    if (kind == 2) r.plan.autonomy = false;
    if (kind == 3) r.plan.footprint_active = false;
    r.step();
    EXPECT_EQ(State::PAUSED, r.core.state()) << kind;
    EXPECT_FALSE(r.send(RESUME, 2)) << kind;
  }
}

TEST(MissionCore, LostDataHoldsThenFaults) {
  for (int kind = 0; kind < 4; ++kind) {
    Rig r;
    r.run();
    const auto lose = [&](bool lost) {
      if (kind == 0) r.odometry = !lost;
      if (kind == 1) r.planner = !lost;
      if (kind == 2) r.bridge = !lost;
      if (kind == 3) r.plan.data_fresh = !lost;
    };
    lose(true);
    r.step(8);
    EXPECT_FALSE(r.core.allowed()) << kind;
    EXPECT_EQ(State::RUNNING, r.core.state()) << kind;
    lose(false);
    r.step(2);
    EXPECT_TRUE(r.core.allowed()) << kind << " a short gap is bridged";
    lose(true);
    r.step(40);
    EXPECT_EQ(State::FAULT, r.core.state()) << kind;
    lose(false);
    r.step(50);
    EXPECT_EQ(State::FAULT, r.core.state()) << kind;
    EXPECT_FALSE(r.core.allowed()) << kind;
    EXPECT_FALSE(r.send(RESUME, 2)) << kind;
    EXPECT_TRUE(r.core.command(r.startCommand("m2"), r.now).accepted) << kind;
  }
}

TEST(MissionCore, StaleOdometryDoesNotCountAsArrival) {
  Rig r;
  r.run();
  r.driveTo(2.2);
  r.odometry = false;
  r.step(6);
  r.x = 3;
  r.step(3);
  EXPECT_EQ(0u, r.core.index());
}

TEST(MissionCore, LocalizationJumpFaults) {
  Rig r;
  r.run();
  r.x = 2.5;  // would also be inside the radius of the first waypoint
  r.step();
  EXPECT_EQ(State::FAULT, r.core.state());
  EXPECT_EQ(0u, r.core.index());
}

TEST(MissionCore, BlockedPathIsNeitherArrivalNorFault) {
  Rig r;
  r.run();
  r.plan.path_found = false;
  r.step(600);
  EXPECT_EQ(State::RUNNING, r.core.state());
  EXPECT_EQ(0u, r.core.index());
}

TEST(MissionCore, ForeignGoalIsNotFollowed) {
  Rig r;
  r.run();
  r.follow_goal = false;
  r.plan.goal_token = static_cast<uint64_t>((r.now + 1)*1e9);
  r.step(2);
  EXPECT_FALSE(r.core.allowed());
}

TEST(MissionCore, CloseWaypointsKeepPermission) {
  Rig r;
  Command c = r.startCommand();
  c.waypoints = {{1.0, 0, 0}, {1.1, 0, 0}, {1.2, 0, 0}, {5, 0, 0}};
  ASSERT_TRUE(r.core.command(c, r.now).accepted);
  r.step(2);
  r.follow_goal = false;  // the planner is a few cycles behind
  for (int i = 0; i < 10; ++i) {
    r.x = std::min(0.55, r.x + 0.08);
    r.step();
    EXPECT_TRUE(r.core.allowed()) << i;
  }
  EXPECT_EQ(3u, r.core.index());
  r.step(10);
  EXPECT_FALSE(r.core.allowed()) << "but not for ever";
}

TEST(MissionCore, ViaPointCountsOnceTheRobotIsPastIt) {
  // Something stands on the corner, so the robot passes 2 m outside of it.
  for (const bool via : {true, false}) {
    Rig rig;
    Command c = rig.make(START, "m1", 1);
    c.waypoints = {{10, 0, 0}, {10, 10, 0}};
    c.waypoints[0].via = via;
    ASSERT_TRUE(rig.core.command(c, rig.now).accepted);
    rig.step(2);
    rig.driveTo(5);
    rig.drive(&rig.y, -2);
    rig.driveTo(11.5);           // not past the line that halves the corner
    EXPECT_EQ(0u, rig.core.index());
    rig.driveTo(12.5);
    EXPECT_EQ(via ? 1u : 0u, rig.core.index());
    EXPECT_EQ(State::RUNNING, rig.core.state());
  }
}

TEST(MissionCore, ViaPointFarAwayIsNotPassed) {
  Rig rig;
  Command c = rig.make(START, "m1", 1);
  c.waypoints = {{10, 0, 0}, {10, 10, 0}, {0, 10, 0}};
  c.waypoints[0].via = c.waypoints[1].via = true;
  ASSERT_TRUE(rig.core.command(c, rig.now).accepted);
  rig.step(2);
  rig.driveTo(5);
  rig.drive(&rig.y, -4);
  rig.driveTo(15);
  EXPECT_EQ(State::RUNNING, rig.core.state());
  EXPECT_EQ(0u, rig.core.index());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
