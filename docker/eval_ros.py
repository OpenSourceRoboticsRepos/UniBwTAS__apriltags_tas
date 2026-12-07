#!/usr/bin/env python3
"""Feed synthetic images to the running apriltags_tas node and store its detections.

Usage (ROS master + node already running): eval_ros.py DATA_DIR OUT_JSON
"""
import json, os, sys, threading
import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from apriltags_msgs.msg import AprilTagDetections


def main():
    data_dir, out_json = sys.argv[1], sys.argv[2]
    gt = json.load(open(os.path.join(data_dir, "gt.json")))
    rospy.init_node("tas_eval", anonymous=True)
    K = gt["K"]
    info = CameraInfo(width=gt["width"], height=gt["height"], distortion_model="plumb_bob",
                      D=[0.0] * 5, K=sum(K, []), R=[1, 0, 0, 0, 1, 0, 0, 0, 1],
                      P=[K[0][0], 0, K[0][2], 0, 0, K[1][1], K[1][2], 0, 0, 0, 1, 0])
    info.header.frame_id = "camera"
    info_pub = rospy.Publisher("/camera/camera_info", CameraInfo, queue_size=1, latch=True)
    img_pub = rospy.Publisher("/camera/image", Image, queue_size=1)
    got = {}
    ev = threading.Event()

    def cb(msg):
        got[msg.header.stamp.secs] = [{"id": int(d.id), "corners": [[p.x, p.y] for p in d.corners_px]}
                               for d in msg.detections]
        ev.set()

    rospy.Subscriber("/apriltag_detector/detections", AprilTagDetections, cb, queue_size=10)
    info_pub.publish(info)
    rospy.sleep(1.0)
    # wait until the node is connected to our image topic
    t0 = rospy.Time.now()
    while img_pub.get_num_connections() == 0 and (rospy.Time.now() - t0).to_sec() < 30:
        info_pub.publish(info)
        rospy.sleep(0.2)
    rospy.sleep(1.0)
    bridge = CvBridge()
    res = {}
    misses = 0
    for k, name in enumerate(sorted(gt["images"])):
        img = cv2.imread(os.path.join(data_dir, name))
        msg = bridge.cv2_to_imgmsg(img, "bgr8")
        msg.header.stamp = rospy.Time(k + 1)
        msg.header.frame_id = "camera"
        ev.clear()
        img_pub.publish(msg)
        deadline = rospy.Time.now() + rospy.Duration(15)
        while (k + 1) not in got and rospy.Time.now() < deadline and not rospy.is_shutdown():
            ev.wait(0.1)
        res[name] = got.get(k + 1)
        misses = misses + 1 if res[name] is None else 0
        if misses >= 3:
            print("[eval_ros] no answer for 3 images in a row - detector node died?")
            break
    json.dump(res, open(out_json, "w"))
    print("[eval_ros] %d/%d images answered -> %s" % (sum(v is not None for v in res.values()), len(res), out_json))


if __name__ == "__main__":
    main()
