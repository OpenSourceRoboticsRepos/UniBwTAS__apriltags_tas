#!/usr/bin/env python3
"""Wait for one AprilTagDetections message, print a summary and save it as JSON. Usage: listen_once.py OUT_JSON"""
import json, sys
import rospy
from apriltags_msgs.msg import AprilTagDetections

rospy.init_node("tas_listen", anonymous=True)
try:
    m = rospy.wait_for_message("/apriltag_detector/detections", AprilTagDetections, timeout=40)
except rospy.ROSException:
    print(0)
    sys.exit(0)
dets = [{"id": int(d.id), "corners": [[p.x, p.y] for p in d.corners_px]} for d in m.detections]
json.dump(dets, open(sys.argv[1], "w"), indent=1)
sys.stderr.write("[demo] first detections: %s\n" % "; ".join(
    "id %d corner0 (%.2f, %.2f)" % (d["id"], d["corners"][0][0], d["corners"][0][1]) for d in dets[:3]))
print(len(dets))
