#!/usr/bin/env python3
"""End-to-end mission tests: real nodes and launch file, simulated Warthog."""
import math
import os
import sys
import unittest

import numpy as np
import rosnode
import rospy
from geometry_msgs.msg import Point, PointStamped, Pose2D, Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from waypoint_mission.msg import MissionRunPermission, MissionStatus
from waypoint_mission.srv import MissionCommand, MissionCommandRequest, PlanRoute, PlanRouteRequest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True   # keep the source tree clean
from fake_warthog import WORLDS, Walls, to_map, to_odom  # noqa: E402

START, PAUSE, RESUME, CANCEL = (MissionCommandRequest.START, MissionCommandRequest.PAUSE,
                                MissionCommandRequest.RESUME, MissionCommandRequest.CANCEL)


class MissionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.truth = cls.status = None
        cls.command = Twist()
        cls.states = []
        cls.reached = []       # truth position whenever a waypoint was reached
        cls.gap = 99.0         # smallest distance between the body and any box
        rospy.Subscriber("/fake/truth", Pose2D, cls.on_truth, queue_size=10)
        rospy.Subscriber("/mission/status", MissionStatus, cls.on_status, queue_size=20)
        rospy.Subscriber("/cmd_vel", Twist, cls.on_command, queue_size=10)
        cls.estop = rospy.Publisher("/velicle_outdoor/emergency_stop", Bool, queue_size=2)
        cls.mute = rospy.Publisher("/fake/mute", String, queue_size=2)
        cls.joy = rospy.Publisher("/joy", Joy, queue_size=2)
        cls.waypoint = rospy.Publisher("/way_point", PointStamped, queue_size=2)
        cls.permission = rospy.Publisher("/mission/run_permission", MissionRunPermission, queue_size=2)
        cls.service = rospy.ServiceProxy("/mission/command", MissionCommand)
        cls.service.wait_for_service(20)
        end = rospy.Time.now() + rospy.Duration(25)
        while rospy.Time.now() < end and not (cls.truth and cls.status and cls.status.robot_position_valid):
            rospy.sleep(0.05)
        rospy.sleep(2.0)       # localPlanner reads its path library

    @classmethod
    def on_truth(cls, pose):
        cls.truth = pose
        for bx, by, half, _ in WORLDS[SCENARIO]["boxes"]:
            cls.gap = min(cls.gap, body_gap(pose, bx, by, half))

    @classmethod
    def on_status(cls, status):
        if not cls.states or cls.states[-1] != status.state_name:
            cls.states.append(status.state_name)
        if cls.status and status.mission_id == cls.status.mission_id and \
                status.current_waypoint > cls.status.current_waypoint:
            cls.reached.append((cls.truth.x, cls.truth.y))
        cls.status = status

    @classmethod
    def on_command(cls, command):
        cls.command = command

    def send(self, command, mission_id, sequence, waypoints=(), frame="map", map_id="campus_warthog", via=()):
        request = MissionCommandRequest(command=command, mission_id=mission_id, sequence=sequence, map_id=map_id)
        request.header.stamp, request.header.frame_id = rospy.Time.now(), frame
        request.waypoints = [Point(*to_map(x, y), 0.0) for x, y in waypoints]
        request.via = via
        reply = self.service(request)
        rospy.loginfo("test: command %d '%s' -> %s %s", command, mission_id, reply.accepted, reply.message)
        return reply.accepted

    def wait(self, condition, timeout, what):
        end = rospy.Time.now() + rospy.Duration(timeout)
        while rospy.Time.now() < end:
            if condition():
                return
            rospy.sleep(0.02)
        self.fail("timeout: %s, state %s '%s'" % (what, self.status.state_name, self.status.message))

    def wait_state(self, name, timeout=5.0):
        self.wait(lambda: self.status.state_name == name, timeout, "state " + name)

    def moving(self):
        return abs(self.command.linear.x) > 0.02 or abs(self.command.angular.z) > 0.02

    def assert_still(self, seconds, why):
        """The robot may roll out for 0.5 s, then nothing may move it."""
        rospy.sleep(0.5)
        begin = self.truth
        end = rospy.Time.now() + rospy.Duration(seconds)
        while rospy.Time.now() < end:
            self.assertFalse(self.moving(), "velocity command although " + why)
            rospy.sleep(0.02)
        self.assertLess(math.hypot(self.truth.x - begin.x, self.truth.y - begin.y), 0.02, why)
        self.assertLess(abs(self.truth.theta - begin.theta), 0.02, why)

    def assert_position_is_base_link(self):
        x, y = to_map(self.truth.x, self.truth.y)
        p = self.status.robot_position
        self.assertLess(math.hypot(p.x - x, p.y - y), 0.12, "position must be base_link, not the LiDAR")


def body_gap(pose, bx, by, half):
    """Distance between the 1.52 x 1.38 m body and a square box, 0: contact."""
    c, s = math.cos(pose.theta), math.sin(pose.theta)
    best = 99.0
    n = 12
    for i in range(n + 1):
        u = -half + 2 * half * i / n
        for px, py in ((u, -half), (u, half), (-half, u), (half, u)):
            dx, dy = bx + px - pose.x, by + py - pose.y
            lx, ly = abs(dx * c + dy * s) - 0.76, abs(-dx * s + dy * c) - 0.69
            best = min(best, math.hypot(max(lx, 0), max(ly, 0)))
    return best


class Flow(MissionTest):
    def test_mission(self):
        # Nothing starts by itself, nor by a waypoint that belongs to no mission.
        self.assertEqual("IDLE", self.status.state_name)
        self.assert_still(1.5, "there is no mission")
        foreign = PointStamped()
        foreign.header.stamp, foreign.header.frame_id = rospy.Time.now(), "map"
        foreign.point.x, foreign.point.y = to_map(4, 0)
        self.waypoint.publish(foreign)
        self.assert_still(2.0, "only a bare /way_point was published")

        # Invalid missions.
        route = [(2.0, 0.0), (3.5, 1.2), (2.0, 2.4)]
        self.assertFalse(self.send(START, "bad", 1, []))
        self.assertFalse(self.send(START, "bad", 1, [(float("nan"), 0)]))
        self.assertFalse(self.send(START, "bad", 1, route, frame="odom"))
        self.assertFalse(self.send(START, "bad", 1, route, map_id="elsewhere"))
        self.assertFalse(self.send(START, "bad", 1, [(1, 1)] * 101))
        self.assert_still(0.5, "every mission was rejected")

        # Start, ignore repeats and foreign ids, visit the waypoints in order.
        self.assertTrue(self.send(START, "m1", 1, route))
        self.wait(self.moving, 3.0, "robot starts")
        self.assertTrue(self.send(START, "m1", 1, route))
        self.assertFalse(self.send(START, "m2", 1, route))
        self.assertFalse(self.send(PAUSE, "m9", 2))
        self.assertFalse(self.send(CANCEL, "m9", 2))
        self.wait(lambda: self.status.current_waypoint == 1, 15, "first waypoint")
        self.assertTrue(self.moving(), "no stop at an intermediate waypoint")
        self.assertTrue(self.send(START, "m1", 1, route))
        self.assertEqual(1, self.status.current_waypoint)
        self.assert_position_is_base_link()

        # Pause keeps the progress, resume continues with the same waypoint.
        self.assertTrue(self.send(PAUSE, "m1", 2))
        self.assert_still(1.5, "the mission is paused")
        self.assertEqual(("PAUSED", 1), (self.status.state_name, self.status.current_waypoint))
        self.assertTrue(self.send(RESUME, "m1", 3))
        self.wait(self.moving, 3.0, "robot continues")
        self.assertFalse(self.send(RESUME, "m1", 1))
        self.wait_state("COMPLETED", 40)
        self.assert_still(1.5, "the mission is completed")
        self.assertEqual(3, self.status.current_waypoint)
        self.assertEqual(3, len(self.reached))
        for (x, y), (gx, gy), limit in zip(self.reached, route, (1.1, 1.1, 1.1)):
            self.assertLess(math.hypot(x - gx, y - gy), limit)
        self.assertNotIn("FAULT", self.states)
        rospy.loginfo("test: robot stands %.2f m from the last waypoint",
                      math.hypot(self.truth.x - route[-1][0], self.truth.y - route[-1][1]))


class Safety(MissionTest):
    def go(self, mission_id):
        """Starts a mission towards a point 4 m ahead and waits for motion."""
        x, y, yaw = self.truth.x, self.truth.y, self.truth.theta
        self.assertTrue(self.send(START, mission_id, 1, [(x + 4 * math.cos(yaw), y + 4 * math.sin(yaw))]))
        self.wait(lambda: abs(self.command.linear.x) > 0.2, 5.0, "robot drives")

    def test_safety(self):
        # Emergency stop: neither START nor RESUME nor its release moves the robot.
        self.estop.publish(True)
        rospy.sleep(0.3)
        self.assertFalse(self.send(START, "e0", 1, [(3, 0)]))
        self.estop.publish(False)
        rospy.sleep(0.3)
        self.go("e1")
        self.estop.publish(True)
        self.wait_state("PAUSED", 1.0)
        self.assertFalse(self.send(RESUME, "e1", 2))
        self.assert_still(1.0, "the emergency stop is active")
        self.estop.publish(False)
        self.assert_still(1.0, "the emergency stop was only released")
        self.assertTrue(self.send(RESUME, "e1", 3))
        self.wait(self.moving, 3.0, "robot continues")
        self.assertTrue(self.send(CANCEL, "e1", 4))
        self.assert_still(1.0, "the mission is cancelled")
        self.assertEqual("CANCELLED", self.status.state_name)

        # set_enabled: false works like the emergency stop.
        enable = rospy.ServiceProxy("/velicle_outdoor/cmd_vel_safety_bridge/set_enabled", SetBool)
        enable(False)
        rospy.sleep(0.2)
        self.assertFalse(self.send(START, "d0", 1, [(3, 0)]))
        enable(True)
        rospy.sleep(0.2)

        # Lost odometry and lost LiDAR.
        for sensor in ("odom", "lidar"):
            self.go("lost-" + sensor)
            self.mute.publish(sensor)
            self.wait(lambda: not self.moving(), 1.2, "stop without " + sensor)
            self.wait_state("FAULT", 5.0)
            self.mute.publish("")
            self.assert_still(1.0, sensor + " came back after a fault")
            self.assertFalse(self.send(RESUME, "lost-" + sensor, 2))

        # Joystick takes the planner over: the mission stops, and because the
        # launch has no joystick enabled the bridge does not pass it on.
        self.go("joy")
        stick = Joy(axes=[0, 0, 1.0, 0, 1.0, 1.0, 0, 0], buttons=[0] * 11)
        self.joy.publish(stick)
        self.wait_state("PAUSED", 1.0)
        self.assert_still(0.7, "the joystick is not enabled")
        stick.axes[2] = -1.0
        self.joy.publish(stick)
        self.assertTrue(self.send(CANCEL, "joy", 2))
        rospy.sleep(0.4)   # until the planner reports the change

        # Mission manager dies: the heartbeat ends, the bridge locks. It comes
        # back without the mission.
        self.go("dead")
        rosnode.kill_nodes(["/waypointMissionManager"])
        self.wait(lambda: not self.moving(), 1.5, "stop without mission manager")
        self.assert_still(1.0, "the mission manager is dead")
        # An old permission does not help either.
        late = MissionRunPermission(mission_id="dead", allowed=True)
        late.header.stamp = rospy.Time.now() - rospy.Duration(5)
        self.permission.publish(late)
        self.assert_still(0.5, "the permission is old")
        self.wait(lambda: self.status.state_name == "IDLE" and self.status.mission_id == "", 10, "restart")
        self.assert_still(1.0, "the restarted manager has no mission")


class Obstacle(MissionTest):
    def test_avoid(self):
        self.assertTrue(self.send(START, "box", 1, [(7.0, 0.0), (8.5, 0.0)]))
        self.wait_state("COMPLETED", 70)
        rospy.loginfo("test: smallest gap between body and box %.2f m", self.gap)
        self.assertLess(self.gap, 2.0, "the box was not on the way")
        self.assertGreater(self.gap, 0.05, "body touched the box")
        self.assertEqual(2, len(self.reached))
        self.assert_position_is_base_link()


class Route(MissionTest):
    """A waypoint right behind the building of the real 2D map, two corners away.
    Without via points the robot stays in front of the wall."""
    GOAL = (28.0, 25.0)   # map frame

    @classmethod
    def setUpClass(cls):
        cls.walls = Walls()
        cls.wall_x, cls.wall_y = to_odom(cls.walls.x, cls.walls.y)
        super().setUpClass()

    @classmethod
    def on_truth(cls, pose):
        super().on_truth(pose)
        dx, dy = cls.wall_x - pose.x, cls.wall_y - pose.y
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        lx, ly = np.abs(dx * c + dy * s) - 0.76, np.abs(-dx * s + dy * c) - 0.69
        gap = np.hypot(np.maximum(lx, 0), np.maximum(ly, 0)).min() - 0.1   # half a cell
        cls.gap = min(cls.gap, gap)

    def plan(self, *goals):
        request = PlanRouteRequest(start=self.status.robot_position, goals=[Point(x, y, 0) for x, y in goals])
        request.header.frame_id = "map"
        planner = rospy.ServiceProxy("/mission/plan_route", PlanRoute)
        planner.wait_for_service(10)
        return planner(request)

    def crosses_wall(self, points):
        return any(self.walls.hit(np.linspace(a[0], b[0], 400), np.linspace(a[1], b[1], 400)).any()
                   for a, b in zip(points, points[1:]))

    def test_corners(self):
        here = (self.status.robot_position.x, self.status.robot_position.y)
        self.assertTrue(self.crosses_wall([here, self.GOAL]), "the waypoint is not hidden")
        refused = self.plan(self.GOAL, (15.0, 12.0))   # inside the building
        self.assertFalse(refused.success)
        self.assertEqual((1, 0), (refused.failed_goal, len(refused.waypoints)))

        route = self.plan(self.GOAL)
        self.assertTrue(route.success, route.message)
        points = [(p.x, p.y) for p in route.waypoints]
        self.assertFalse(self.crosses_wall([here] + points))
        self.assertEqual(self.GOAL, points[-1])
        self.assertEqual([True] * (len(points) - 1) + [False], list(route.via))
        self.assertGreater(len(points), 2)
        self.assert_still(1.0, "the route was only planned")

        points = [to_odom(*p) for p in points]
        self.assertFalse(self.send(START, "r0", 1, points, via=route.via[:-1]))
        self.assertTrue(self.send(START, "r1", 1, points, via=route.via))
        self.wait_state("COMPLETED", 90)
        self.assertLess(math.hypot(self.truth.x - points[-1][0], self.truth.y - points[-1][1]), 1.1)
        rospy.loginfo("test: route %s, smallest gap to walls and boxes %.2f m", points, self.gap)
        self.assertGreater(self.gap, 0.0, "body touched something")
        self.assertNotIn("FAULT", self.states)


SCENARIOS = {"flow": Flow, "safety": Safety, "obstacle": Obstacle, "slope": Obstacle,
             "route": Route, "route_blocked": Route}

if __name__ == "__main__":
    import rostest
    SCENARIO = rospy.myargv(sys.argv)[1]
    rospy.init_node("mission_system_test")
    rostest.rosrun("velicle_outdoor", "mission_" + SCENARIO, SCENARIOS[SCENARIO])
