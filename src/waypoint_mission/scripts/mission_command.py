#!/usr/bin/env python3
"""Send a mission command from a program or a terminal, without RViz.

  rosrun waypoint_mission mission_command.py mission.json
  rosrun waypoint_mission mission_command.py - < mission.json

mission.json has the layout described in README.md, for example
  {"version": 1, "command": "START", "mission_id": "mission_001", "sequence": 1,
   "map_id": "campus_warthog", "frame_id": "map", "waypoint_count": 2,
   "waypoints": [[2.5, 1.0], [5.0, 3.2]]}
A START makes the robot drive. Exit code: 0 accepted, 1 rejected, 2 bad input.
"""
import json
import sys

import rospy
from geometry_msgs.msg import Point
from waypoint_mission.srv import MissionCommand, MissionCommandRequest


def to_request(mission):
    """JSON mission -> service request. Raises ValueError for a bad layout."""
    if mission.get("version") != 1:
        raise ValueError("unsupported version %r" % mission.get("version"))
    if mission.get("command") not in ("START", "PAUSE", "RESUME", "CANCEL"):
        raise ValueError("unknown command %r" % mission.get("command"))
    request = MissionCommandRequest()
    request.command = getattr(MissionCommandRequest, mission["command"])
    request.mission_id = str(mission["mission_id"])
    request.sequence = int(mission["sequence"])
    request.map_id = str(mission.get("map_id", ""))
    request.header.frame_id = str(mission.get("frame_id", ""))
    waypoints = mission.get("waypoints", [])
    if request.command == MissionCommandRequest.START and mission.get("waypoint_count") != len(waypoints):
        raise ValueError("waypoint_count is %r but %d waypoints arrived" % (mission.get("waypoint_count"), len(waypoints)))
    for w in waypoints:
        if len(w) not in (2, 3):
            raise ValueError("a waypoint needs [x, y] or [x, y, z]: %r" % (w,))
        request.waypoints.append(Point(*[float(v) for v in (list(w) + [0.0])[:3]]))
    return request


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    try:
        with (sys.stdin if sys.argv[1] == "-" else open(sys.argv[1])) as stream:
            request = to_request(json.load(stream))
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        print("Bad mission: %s" % error, file=sys.stderr)
        return 2
    rospy.init_node("mission_command", anonymous=True)
    try:
        rospy.wait_for_service("/mission/command", timeout=3.0)
        request.header.stamp = rospy.Time.now()
        reply = rospy.ServiceProxy("/mission/command", MissionCommand)(request)
    except (rospy.ROSException, rospy.ServiceException) as error:
        print("Mission manager did not answer: %s" % error, file=sys.stderr)
        return 1
    print("%s: %s" % ("accepted" if reply.accepted else "REJECTED", reply.message))
    return 0 if reply.accepted else 1


if __name__ == "__main__":
    sys.exit(main())
