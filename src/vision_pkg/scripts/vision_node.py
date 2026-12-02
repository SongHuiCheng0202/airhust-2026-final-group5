#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉前端：只做识别，不做控制
订阅 /usb_cam/image_raw, /mission/phase
发布 /vision/qr, /vision/pad
"""
import os
import sys

import rospkg
import rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# 让 Python 能找到同目录的 vision_utils.py（rosrun 时 __file__ 指向 devel 副本）
_PKG = rospkg.RosPack().get_path("vision_pkg")
sys.path.insert(0, os.path.join(_PKG, "scripts"))

from vision_utils import decode_qr, PadYolo      # noqa: E402

TEMPLATE_DIR = os.path.join(_PKG, "templates")

bridge = CvBridge()
latest = {"frame": None}
phase = {"cur": ""}


def image_cb(msg):
    latest["frame"] = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")


def phase_cb(msg):
    phase["cur"] = msg.data


def main():
    rospy.init_node("vision_node")

    weights = rospy.get_param("~weights", "")
    if not weights or not os.path.exists(weights):
        rospy.logwarn("模型路径无效: %s", weights)

    matcher = PadYolo(weights) if weights and os.path.exists(weights) else None

    rospy.Subscriber("/usb_cam/image_raw", Image, image_cb, queue_size=1)
    rospy.Subscriber("/mission/phase", String, phase_cb, queue_size=1)

    qr_pub = rospy.Publisher("/vision/qr", String, queue_size=1)
    pad_pub = rospy.Publisher("/vision/pad", String, queue_size=1)

    rate = rospy.Rate(2)          # 2Hz
    last_qr = ""

    while not rospy.is_shutdown():
        frame = latest["frame"]
        cur = phase["cur"]

        if frame is not None and cur == "QR":
            texts = decode_qr(frame)
            if texts:
                t = texts[0].strip().lower()
                if t != last_qr:
                    qr_pub.publish(String(data=t))
                    rospy.loginfo("发 QR: %s", t)
                    last_qr = t

        elif frame is not None and cur == "VISION" and matcher is not None:
            res = matcher.match(frame, min_inliers=15)
            if res:
                pad_pub.publish(String(data=res[0]["name"]))
                rospy.loginfo("发 PAD: %s (conf=%d)", res[0]["name"], res[0]["inliers"])

        rate.sleep()


if __name__ == "__main__":
    main()
