#include <gtest/gtest.h>
#include <cmath>
#include <string>
#include <vector>
#include <waypoint_mission/route_core.h>

using namespace waypoint_mission;

// A 40 x 40 m field with its lower left corner at (-5, -5), free unless painted.
struct Field {
  static const int kSize = 200;
  std::vector<int8_t> cells = std::vector<int8_t>(kSize*kSize, 0);

  void paint(double x1, double y1, double x2, double y2, int8_t value) {
    for (int r = 0; r < kSize; ++r)
      for (int c = 0; c < kSize; ++c) {
        const double x = -5 + (c + 0.5)*0.2, y = -5 + (r + 0.5)*0.2;
        if (x > x1 && x < x2 && y > y1 && y < y2) cells[r*kSize + c] = value;
      }
  }
  Route plan(const Waypoint& robot, const std::vector<Waypoint>& goals) const {
    const RouteMap map(kSize, kSize, 0.2, -5, -5, cells);
    return RoutePlanner(map, RouteConfig()).plan(robot, goals);
  }
  // Smallest distance between the chain of waypoints and any painted cell.
  double clearance(Waypoint from, const Route& route) const {
    double best = 1e9;
    for (const Waypoint& to : route.waypoints) {
      const int steps = static_cast<int>(std::hypot(to.x - from.x, to.y - from.y)/0.1) + 1;
      for (int i = 0; i <= steps; ++i) {
        const double x = from.x + (to.x - from.x)*i/steps, y = from.y + (to.y - from.y)*i/steps;
        for (int k = 0; k < kSize*kSize; ++k)
          if (cells[k])
            best = std::min(best, std::hypot(-5 + (k%kSize + 0.5)*0.2 - x, -5 + (k/kSize + 0.5)*0.2 - y));
      }
      from = to;
    }
    return best;
  }
};

TEST(RouteCore, StraightLineNeedsNoViaPoint) {
  Field field;
  const Route route = field.plan({0, 0, 0}, {{20, 10, 0}, {20, 25, 0}});
  ASSERT_TRUE(route.ok) << route.message;
  ASSERT_EQ(2u, route.waypoints.size());
  EXPECT_EQ((Waypoint{20, 10, 0}), route.waypoints[0]);
  EXPECT_EQ((Waypoint{20, 25, 0}), route.waypoints[1]);
}

TEST(RouteCore, ViaPointsLeadAroundAWall) {
  Field field;
  field.paint(8, -6, 9, 20, 100);   // open only at the upper end
  const Waypoint robot{0, 0, 0};
  const Route route = field.plan(robot, {{18, 0, 2}});
  ASSERT_TRUE(route.ok) << route.message;
  ASSERT_GE(route.waypoints.size(), 2u);
  EXPECT_LE(route.waypoints.size(), 4u);
  for (size_t i = 0; i < route.waypoints.size(); ++i) {
    EXPECT_EQ(i + 1 < route.waypoints.size(), route.waypoints[i].via);
    if (i) { EXPECT_GE(route.waypoints[i].z, route.waypoints[i - 1].z); }
  }
  EXPECT_EQ((Waypoint{18, 0, 2}), route.waypoints.back());
  // The robot turns off 1 m before a via point and needs 0.7 m to the wall.
  EXPECT_GE(field.clearance(robot, route), 1.7);
}

TEST(RouteCore, KeepsTheOrderOfTheGoals) {
  Field field;
  field.paint(8, -6, 9, 20, 100);
  const std::vector<Waypoint> goals{{18, 0, 0}, {3, 3, 0}, {18, 5, 0}};
  const Route route = field.plan({0, 0, 0}, goals);
  ASSERT_TRUE(route.ok) << route.message;
  std::vector<Waypoint> visited;
  for (const Waypoint& w : route.waypoints)
    if (!w.via) visited.push_back(w);
  EXPECT_TRUE(visited == goals);
  EXPECT_GE(route.waypoints.size(), 6u);
}

TEST(RouteCore, PassesNarrowPlacesButNotNarrowerThanTheRobot) {
  Field field;
  field.paint(8, -6, 9, 10, 100);
  field.paint(8, 12.6, 9, 36, 100);   // 2.6 m gap
  Route route = field.plan({0, 0, 0}, {{18, 0, 0}});
  ASSERT_TRUE(route.ok) << route.message;
  EXPECT_GE(field.clearance({0, 0, 0}, route), 0.95);
  field.paint(8, 11.6, 9, 13, 100);   // 1.6 m gap
  route = field.plan({0, 0, 0}, {{18, 0, 0}});
  EXPECT_FALSE(route.ok);
  EXPECT_EQ(0, route.failed_goal);
  EXPECT_TRUE(route.waypoints.empty());
}

TEST(RouteCore, RefusesBadGoalsInsteadOfMovingThem) {
  Field field;
  field.paint(8, -6, 9, 20, 100);
  field.paint(20, 20, 30, 30, -1);
  const double nan = std::nan("");
  const Waypoint bad[] = {{8.5, 0, 0}, {7.6, 0, 0}, {25, 25, 0}, {100, 0, 0}, {nan, 0, 0}, {0, -4.99, 0}};
  for (int i = 0; i < 5; ++i) {
    const Route route = field.plan({0, 0, 0}, {{3, 3, 0}, bad[i]});
    EXPECT_FALSE(route.ok) << i;
    EXPECT_EQ(1, route.failed_goal) << i;
    EXPECT_NE(std::string::npos, route.message.find("WP2")) << route.message;
    EXPECT_TRUE(route.waypoints.empty());
  }
  EXPECT_FALSE(field.plan({0, 0, 0}, {}).ok);
  // 0.9 m from the wall is close, but the robot fits.
  EXPECT_TRUE(field.plan({0, 0, 0}, {{7.1, 0, 0}}).ok);
}

TEST(RouteCore, UnscannedGroundOnlyAroundTheRobot) {
  Field field;
  field.paint(-1.5, -1.5, 1.5, 1.5, -1);   // the mapping run started here
  EXPECT_TRUE(field.plan({0, 0, 0}, {{10, 0, 0}}).ok);
  // Neither a goal there nor a way across it.
  EXPECT_FALSE(field.plan({10, 0, 0}, {{0, 0, 0}}).ok);
  field.paint(12, -6, 14, 36, -1);
  EXPECT_FALSE(field.plan({0, 0, 0}, {{20, 0, 0}}).ok);
}

TEST(RouteCore, WallsNextToTheRobotStayWalls) {
  Field field;
  field.paint(0.8, -6, 1.0, 36, 100);   // closed, 0.9 m in front of the robot
  EXPECT_FALSE(field.plan({0, 0, 0}, {{2.5, 0, 0}}).ok);
  EXPECT_TRUE(field.plan({0, 0, 0}, {{-1, 10, 0}}).ok);
}

TEST(RouteCore, RobotOutsideTheMapOrOnAWall) {
  Field field;
  field.paint(8, -6, 9, 20, 100);
  for (const Waypoint& robot : {Waypoint{-50, 0, 0}, Waypoint{8.5, 0, 0}, Waypoint{std::nan(""), 0, 0}}) {
    const Route route = field.plan(robot, {{3, 3, 0}});
    EXPECT_FALSE(route.ok);
    EXPECT_EQ(-1, route.failed_goal);
  }
}

TEST(RouteCore, WaypointsOnTopOfEachOther) {
  Field field;
  const Route route = field.plan({0, 0, 0}, {{0.02, 0, 0}, {5, 0, 0}, {5, 0, 0}});
  ASSERT_TRUE(route.ok) << route.message;
  EXPECT_EQ(3u, route.waypoints.size());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
