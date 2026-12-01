#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五关 · 视觉主线
流程：起飞 → 跳关通道 → 二维码上方 → 解码 → 悬停保持
"""

import rospy
import cv2
import numpy as np
import os
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode
from cv_bridge import CvBridge

from vision_utils import decode_qr, PadYolo
matcher = PadYolo("/home/airhust/runs/detect/train-4/weights/best.pt")


TEMPLATE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "templates")


SIGN_X = 1       # 如果修正方向反了，改成 -1
SIGN_Y = 1

# ==================== 配置 ====================
WAYPOINTS = [
    (0.0,   0.0, 1.2),        # 0 起飞点上方
    (0.0,  -3.0, 1.2),        # 1 跳关通道入口
    (4.0,  -3.0, 1.2),        # 2 通道中段（插点，防冲刺）
    (8.0,  -3.0, 1.2),        # 3 通道中段
    (11.5, -3.0, 1.2),        # 4 通道出口
    (13.0,  0.0, 1.5),        # 5 二维码上方
]
SCAN_POINTS = [
    (15.0,  2.0, 1.5),
    (15.0,  0.0, 1.5),
    (15.0, -2.0, 1.5),
]

ARRIVE_TOL  = 0.20
DECODE_TIME = 3.0             # 解码停留时间（秒）
QR_OK       = ["doubao", "qianwen", "pangu"]

# ==================== 全局 ====================
bridge = CvBridge()
latest = {"frame": None}
tick = 0                      # 主循环计数（分频用）

drone = {
    "connected": False,
    "armed":     False,
    "mode":      "",
    "pos":       None,
    "origin":    None,
    "phase":     "goto",      # goto → decode → done
    "wp":        0,
    "phase_t":   None,
    "last_req":  None,
    "votes":     {},          # QR 字符串 → 票数
    "scan_idx": 0,            # 正在扫第几块
    "scan_result": {},        # "doubao" → (x, y)
    "scan_t": None,
    "scan_samples": {},
    "scan_n": 0,
    "image_wp": None,       # 目标图片的 (x, y)
    "servo_err": None,      # 最近一次伺服误差（米）
    "qr_name": None,
    "scan_scores": {},
    "scan_n": 0
}


# ==================== 回调 ====================
def image_cb(msg):
    latest["frame"] = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")


def state_cb(msg):
    drone["connected"] = msg.connected
    drone["armed"] = msg.armed
    drone["mode"] = msg.mode


def odom_cb(msg):
    p = msg.pose.pose.position
    drone["pos"] = (p.x, p.y, p.z)
    if drone["origin"] is None:
        drone["origin"] = (p.x, p.y, p.z)


# ==================== 工具 ====================
def arrived(tgt, tol=ARRIVE_TOL):
    pos = drone["pos"]
    if pos is None:
        return False
    return (abs(pos[0] - tgt[0]) < tol and
            abs(pos[1] - tgt[1]) < tol and
            abs(pos[2] - tgt[2]) < tol)


def do_decode(now):
    """停留期间每 0.5 秒解一次，投票"""
    global tick
    tick += 1

    if tick % 10 == 0 and latest["frame"] is not None:
        texts = decode_qr(latest["frame"])
        if texts:
            t = texts[0].strip().lower()
            drone["votes"][t] = drone["votes"].get(t, 0) + 1
            rospy.loginfo("  [QR] %s （累计 %d 票）", t, drone["votes"][t])

    if (now - drone["phase_t"]).to_sec() > DECODE_TIME:
        if drone["votes"]:
            best = max(drone["votes"], key=drone["votes"].get)
            n = drone["votes"][best]
            flag = "✅ 合法" if best in QR_OK else "⚠️ 不在预期集合内"
            rospy.loginfo("=== QR 结果: %s（%d 票）%s ===", best, n, flag)
            drone["qr_name"] = best          # ← 加这行
        else:
            rospy.loginfo("=== QR 解码失败 ===")
        drone["phase"] = "scan"


# ==================== 主程序 ====================
def main():
    rospy.init_node("mission")

    rospy.Subscriber("/usb_cam/image_raw", Image, image_cb, queue_size=1)
    rospy.Subscriber("/mavros/state", State, state_cb, queue_size=10)
    rospy.Subscriber("/mavros/local_position/odom", Odometry, odom_cb, queue_size=10)
    sp_pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)

    rospy.loginfo("等待 mavros 服务…")
    rospy.wait_for_service("/mavros/cmd/arming")
    rospy.wait_for_service("/mavros/set_mode")
    arming_srv   = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
    set_mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    ans = input("确认场地安全，输入 1 起飞: ")
    if ans.strip() != "1":
        return

    rate = rospy.Rate(20)
    
    loop_count = 0

    while not rospy.is_shutdown():
    
        loop_count += 1
        
        if not drone["connected"] or drone["pos"] is None:
            rospy.loginfo_throttle(2, "等待飞控/位置…")
            rate.sleep()
            continue

        now   = rospy.Time.now()
        phase = drone["phase"]

        # ---------- ① 目标 ----------
        if phase == "goto":
            tgt = WAYPOINTS[drone["wp"]]
        elif phase == "scan":
            tgt = SCAN_POINTS[drone["scan_idx"]]
        elif phase in ("goto_image", "servo"):
            tgt = (drone["image_wp"][0], drone["image_wp"][1], 1.4)
        else:
            tgt = WAYPOINTS[-1]          # decode / done：原地保持

        # ---------- ② 发 setpoint ----------
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = 3064                 # 位置 + yaw
        sp.position.x, sp.position.y, sp.position.z = tgt
        sp.yaw = 0.0
        sp_pub.publish(sp)

        # ---------- ③ 每 3 秒请求模式/解锁 ----------
        if drone["last_req"] is None or (now - drone["last_req"]).to_sec() > 3.0:
            if drone["mode"] != "OFFBOARD":
                set_mode_srv(custom_mode="OFFBOARD")
            elif not drone["armed"]:
                arming_srv(True)
            drone["last_req"] = now

        # ---------- ④ 阶段推进 ----------
        if phase == "goto":
            if arrived(tgt):
                rospy.loginfo("到达航点 %d: (%.2f, %.2f, %.2f)",
                              drone["wp"], tgt[0], tgt[1], tgt[2])
                drone["wp"] += 1
                if drone["wp"] >= len(WAYPOINTS):
                    rospy.loginfo("=== 已到二维码上方，开始解码 ===")
                    drone["phase"] = "decode"
                    drone["phase_t"] = now
                    drone["votes"] = {}

        elif phase == "decode":
            do_decode(now)
            
        elif phase == "scan":
            if arrived(tgt):
                if loop_count % 10 == 0 and latest["frame"] is not None:
                    res = matcher.match(latest["frame"], min_inliers=15)
                    cv2.imwrite("/tmp/train_%d_%d.png"
                                % (drone["scan_idx"], drone["scan_n"]),
                                latest["frame"])
                    res = matcher.match(latest["frame"], min_inliers=15)
                    if res:
                        h, w = latest["frame"].shape[:2]
                        cxi, cyi = w / 2.0, h / 2.0
                        best = min(res, key=lambda r: (r["uv"][0] - cxi) ** 2 +
                                                       (r["uv"][1] - cyi) ** 2)
                        d = ((best["uv"][0] - cxi) ** 2 + (best["uv"][1] - cyi) ** 2) ** 0.5
                        if d < 140:
                            drone["scan_scores"].setdefault(best["name"], []).append(best["inliers"])
                            rospy.loginfo("    采样: %s conf=%d 距中心=%.0fpx",
                                          best["name"], best["inliers"], d)
                    drone["scan_n"] += 1

                if drone["scan_n"] >= 8:
                    scores = {}
                    for name, vals in drone["scan_scores"].items():
                        if vals:
                            scores[name] = sum(vals) / float(len(vals))

                    if scores:
                        ranked = sorted(scores.items(), key=lambda kv: kv[1], reverse=True)
                        bn, bs = ranked[0]
                        second = ranked[1][1] if len(ranked) > 1 else 0
                        rospy.loginfo("    平均分: %s",
                                      {k: round(v, 1) for k, v in scores.items()})
                        if bs > 18 and (bs - second) > 8:
                            drone["scan_result"][bn] = (tgt[0], tgt[1])
                            rospy.loginfo("  位置 (%.1f, %.1f) → %s（平均 %d）",
                                          tgt[0], tgt[1], bn, int(bs))
                        else:
                            rospy.logwarn("  位置 (%.1f, %.1f) → 区分度不足，跳过",
                                          tgt[0], tgt[1])
                    else:
                        rospy.logwarn("  位置 (%.1f, %.1f) → 未识别", tgt[0], tgt[1])

                    drone["scan_idx"] += 1
                    drone["scan_n"] = 0
                    drone["scan_scores"] = {}

                    if drone["scan_idx"] >= len(SCAN_POINTS):
                        rospy.loginfo("=== 扫描完成: %s ===", drone["scan_result"])
                        qn = drone.get("qr_name")
                        if qn in drone["scan_result"]:
                            drone["image_wp"] = drone["scan_result"][qn]
                            rospy.loginfo("🎯 QR=%s → 目标在 (%.1f, %.1f)",
                                          qn, drone["image_wp"][0], drone["image_wp"][1])
                            drone["phase"] = "goto_image"
                        else:
                            rospy.logwarn("QR=%s 无对应结果", qn)
                            drone["phase"] = "done"
        elif phase == "goto_image":
            if arrived(tgt, 0.3):
                rospy.loginfo("=== 已到目标图片上方，开始视觉伺服 ===")
                drone["phase"] = "servo"

        elif phase == "servo":
            # 每 10 轮做一次伺服修正（0.5 秒）
            if loop_count % 10 == 0 and latest["frame"] is not None:
                res = matcher.match(latest["frame"], min_inliers=25)
                target = None
                for r in res:
                    if r["name"] == drone["qr_name"]:
                        target = r
                        break

                if target is not None:
                    h, w = latest["frame"].shape[:2]
                    cx_img, cy_img = w / 2.0, h / 2.0
                    scale = 0.6 / max(target["width_px"], 1.0)      # 米/像素

                    # 像素偏差 → 米
                    ex_px = target["uv"][0] - cx_img
                    ey_px = target["uv"][1] - cy_img

                    # ⚠️ 方向映射需要实测校准（见第三节）
                    dx = -SIGN_Y * ey_px * scale
                    dy = -SIGN_X * ex_px * scale

                    err = (dx * dx + dy * dy) ** 0.5
                    drone["servo_err"] = err
                    rospy.loginfo("  伺服: 像素误差=(%.0f, %.0f) 米误差=%.2f",
                                  ex_px, ey_px, err)

                    # 小步修正（增益 0.6，避免过冲）
                    if err > 0.12:
                        nx, ny, _ = tgt
                        tgt = (nx + 0.6 * dx, ny + 0.6 * dy, 1.4)
                    else:
                        rospy.loginfo("=== 对准完成（误差 %.2f m），开始降落 ===", err)
                        drone["phase"] = "land"
                else:
                    rospy.loginfo_throttle(2, "  伺服: 画面里没找到目标图片")

        elif phase == "land":
            if not drone.get("land_sent"):
                set_mode_srv(custom_mode="AUTO.LAND")
                drone["land_sent"] = True
                rospy.loginfo("请求 AUTO.LAND")
            if drone["pos"][2] < 0.10:
                rospy.loginfo("=== 降落完成，任务结束 ===")
                drone["phase"] = "done"

        else:  # done
            rospy.loginfo_throttle(5, "任务阶段完成，悬停保持中（Ctrl+C 退出）")

        rate.sleep()


if __name__ == "__main__":
    main()
