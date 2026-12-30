#!/usr/bin/env python3
"""Kinematic Warthog with a ray-cast LiDAR for mission_system.test.

Follows /cmd_vel and publishes what the EKF, the IMU and the LiDAR driver
publish on the robot. The world is a ground plane, optionally followed by a
slope, with boxes standing on it, or with the walls of the 2D campus map. All
coordinates are in the odom frame unless they say map.
"""
import math
import os
import sys
import threading

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import Pose2D, TransformStamped, Twist
from nav_msgs.msg import Odometry
from PIL import Image
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from tf.transformations import euler_matrix, quaternion_from_euler

LIDAR_Z = 0.93
BASE_HEIGHT = 0.30
WALL_HEIGHT = 2.5
MAX_ACCEL, MAX_YAW_ACCEL = 3.0, 6.0   # of the wheel controller
# map -> odom of system_campus_outdoor.launch
MAP_X, MAP_Y, MAP_YAW = 0.022, -0.030, 2 * math.atan2(0.918791, 0.394744)


def to_map(x, y):
    c, s = math.cos(MAP_YAW), math.sin(MAP_YAW)
    return MAP_X + c * x - s * y, MAP_Y + s * x + c * y


def to_odom(x, y):
    c, s = math.cos(MAP_YAW), math.sin(MAP_YAW)
    return c * (x - MAP_X) + s * (y - MAP_Y), -s * (x - MAP_X) + c * (y - MAP_Y)


class Walls:
    """Black cells of the 2D map that the outdoor launch loads."""
    def __init__(self):
        folder = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "maps", "map_2D")
        with open(os.path.join(folder, "map_2D.yaml")) as stream:
            info = yaml.safe_load(stream)
        self.cell, self.origin = info["resolution"], info["origin"][:2]
        self.grid = np.array(Image.open(os.path.join(folder, info["image"])).convert("L"))[::-1] < 50
        rows, columns = np.nonzero(self.grid)
        self.x = self.origin[0] + (columns + 0.5) * self.cell   # map frame
        self.y = self.origin[1] + (rows + 0.5) * self.cell

    def hit(self, x, y):
        """Whether points of the map frame lie in a wall."""
        c = np.floor((np.asarray(x) - self.origin[0]) / self.cell).astype(int)
        r = np.floor((np.asarray(y) - self.origin[1]) / self.cell).astype(int)
        inside = (c >= 0) & (r >= 0) & (c < self.grid.shape[1]) & (r < self.grid.shape[0])
        return inside & self.grid[np.where(inside, r, 0), np.where(inside, c, 0)]


# slope_x: where the slope starts, slope: its gradient, boxes: x, y, half size, height
# start: x, y, yaw in the map frame, for worlds with walls
CORNER = dict(slope_x=100.0, slope=0.0, boxes=[], start=(28.0, -1.0, 0.0))
WORLDS = {
    "route": CORNER,
    # Something stands right on the corner of the route, too big to get within 1 m of
    # the via point.
    "route_blocked": dict(CORNER, boxes=[to_odom(34.9, 2.1) + (0.6, 1.5)]),
    "flow": dict(slope_x=100.0, slope=0.0, boxes=[]),
    "safety": dict(slope_x=100.0, slope=0.0, boxes=[]),
    "obstacle": dict(slope_x=100.0, slope=0.0, boxes=[(3.5, 0.15, 0.3, 0.8)]),
    "slope": dict(slope_x=1.5, slope=np.tan(np.radians(10.0)), boxes=[(5.0, 0.15, 0.3, 0.8)]),
}


class FakeWarthog:
    def __init__(self, world):
        self.world = world
        self.lock = threading.Lock()
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.walls = None
        if "start" in world:
            self.walls = Walls()
            (self.x, self.y), self.yaw = to_odom(*world["start"][:2]), world["start"][2] - MAP_YAW
        self.command = (0.0, 0.0)
        self.command_time = rospy.Time(0)
        self.muted = ""
        elevation = np.radians(np.concatenate([np.linspace(-50, -16, 14), np.linspace(-14, 12, 18)]))
        self.azimuth = azimuth = np.radians(np.arange(0, 360, 0.6))
        e, a = [g.ravel() for g in np.meshgrid(elevation, azimuth, indexing="ij")]
        self.rays = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], axis=1)
        self.random = np.random.RandomState(1)

        self.odom_pub = rospy.Publisher("/outdoor_waypoint_nav/odometry/filtered", Odometry, queue_size=5)
        self.imu_pub = rospy.Publisher("/imu/data_new", Imu, queue_size=5)
        self.cloud_pub = rospy.Publisher("/rslidar_points", PointCloud2, queue_size=2)
        self.truth_pub = rospy.Publisher("/fake/truth", Pose2D, queue_size=5)
        self.tf = tf2_ros.TransformBroadcaster()
        self.static_tf = tf2_ros.StaticTransformBroadcaster()
        mount = TransformStamped()
        mount.header.stamp = rospy.Time.now()
        mount.header.frame_id, mount.child_frame_id = "base_link", "rslidar"
        mount.transform.translation.z = LIDAR_Z
        mount.transform.rotation.w = 1.0
        self.static_tf.sendTransform(mount)
        rospy.Subscriber("/cmd_vel", Twist, self.on_command, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("/fake/mute", String, self.on_mute, queue_size=5)
        rospy.Timer(rospy.Duration(0.02), self.until_shutdown(self.move))
        rospy.Timer(rospy.Duration(0.1), self.until_shutdown(self.scan))

    @staticmethod
    def until_shutdown(callback):
        def run(event):
            try:
                callback(event)
            except rospy.ROSException:   # topics are closed while exiting
                if not rospy.is_shutdown():
                    raise
        return run

    def on_command(self, message):
        self.command = (message.linear.x, message.angular.z)
        self.command_time = rospy.Time.now()

    def on_mute(self, message):
        self.muted = message.data

    def height(self, x):
        return np.maximum(0.0, x - self.world["slope_x"]) * self.world["slope"]

    def tilt(self, x, yaw):
        """Roll and pitch of a body standing on the ground, 1.2 m wheelbase."""
        gradient = float(self.height(x + 0.6) - self.height(x - 0.6)) / 1.2
        pitch = -np.arctan(gradient * np.cos(yaw))
        return np.arctan(-gradient * np.sin(yaw) * np.cos(pitch)), pitch

    def move(self, _):
        now = rospy.Time.now()
        with self.lock:
            v, w = self.command if (now - self.command_time).to_sec() < 0.5 else (0.0, 0.0)
            dt = 0.02
            self.v += np.clip(v - self.v, -MAX_ACCEL * dt, MAX_ACCEL * dt)
            self.w += np.clip(w - self.w, -MAX_YAW_ACCEL * dt, MAX_YAW_ACCEL * dt)
            self.yaw += self.w * dt
            _, pitch = self.tilt(self.x, self.yaw)
            self.x += self.v * np.cos(self.yaw) * np.cos(pitch) * dt
            self.y += self.v * np.sin(self.yaw) * np.cos(pitch) * dt
            x, y, yaw, v, w = self.x, self.y, self.yaw, self.v, self.w
        self.truth_pub.publish(Pose2D(x, y, yaw))
        roll, pitch = self.tilt(x, yaw)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = now, "imu_link"
        q = quaternion_from_euler(roll, pitch, 0.0)
        imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = q
        self.imu_pub.publish(imu)
        if self.muted == "odom":
            return
        odom = Odometry()   # planar, like the EKF of the robot
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now, "odom", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        q = quaternion_from_euler(0, 0, yaw)
        o = odom.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
        self.odom_pub.publish(odom)
        t = TransformStamped()
        t.header, t.child_frame_id = odom.header, "base_link"
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation = o
        self.tf.sendTransform(t)

    def scan(self, _):
        if self.muted == "lidar":
            return
        with self.lock:
            stamp, x, y, yaw = rospy.Time.now(), self.x, self.y, self.yaw
        roll, pitch = self.tilt(x, yaw)
        rotation = euler_matrix(roll, pitch, yaw)[:3, :3]
        base = np.array([x, y, float(self.height(x)) + BASE_HEIGHT])
        origin = base + rotation @ np.array([0, 0, LIDAR_Z])
        d = self.rays @ rotation.T
        best = np.full(len(d), np.inf)
        slope_x, slope = self.world["slope_x"], self.world["slope"]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = -origin[2] / d[:, 2]
            best = np.where((t > 0) & (origin[0] + t * d[:, 0] <= slope_x), t, best)
            t = ((origin[0] - slope_x) * slope - origin[2]) / (d[:, 2] - slope * d[:, 0])
            best = np.where((t > 0) & (origin[0] + t * d[:, 0] > slope_x), np.minimum(best, t), best)
            for bx, by, half, tall in self.world["boxes"]:
                low = np.array([bx - half, by - half, -1.0])
                high = np.array([bx + half, by + half, float(self.height(bx)) + tall])
                t1, t2 = (low - origin) / d, (high - origin) / d
                near, far = np.minimum(t1, t2).max(axis=1), np.maximum(t1, t2).min(axis=1)
                best = np.where((near > 0) & (near <= far), np.minimum(best, near), best)
        if self.walls:   # flat worlds only
            reach = np.arange(0.4, 30.0, 0.1)
            a = (self.azimuth + yaw)[:, None]
            hit = self.walls.hit(*to_map(x + reach * np.cos(a), y + reach * np.sin(a)))
            distance = np.where(hit.any(axis=1), reach[hit.argmax(axis=1)], np.inf)
            t = np.tile(distance, len(d) // len(distance)) / np.hypot(d[:, 0], d[:, 1])
            with np.errstate(invalid="ignore"):
                top = origin[2] + t * d[:, 2]
                best = np.where((top > 0) & (top < WALL_HEIGHT), np.minimum(best, t), best)
        keep = (best > 1.2) & (best < 30.0)
        points = self.rays[keep] * (best[keep] + self.random.normal(0, 0.01, keep.sum()))[:, None]
        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = stamp, "rslidar"
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(("x", "y", "z", "intensity"))]
        cloud.point_step, cloud.row_step, cloud.is_dense = 16, 16 * len(points), True
        cloud.data = np.hstack([points, np.zeros((len(points), 1))]).astype(np.float32).tobytes()
        self.cloud_pub.publish(cloud)


if __name__ == "__main__":
    rospy.init_node("fake_warthog")
    FakeWarthog(WORLDS[rospy.myargv(sys.argv)[1]])
    rospy.spin()
