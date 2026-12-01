#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉识别函数集合（板块四 五关共用）"""

import cv2
import numpy as np
import pytesseract
import os



# ===== 颜色 =====
HSV_RANGES = {
    "red":   [((0,   100, 100), (10,  255, 255)),
              ((170, 100, 100), (179, 255, 255))],
    "green": [((35,  100, 100), (85,  255, 255))],
    "blue":  [((100, 100, 100), (130, 255, 255))],
}


def detect_center_color_hsv(frame):
    """中心 60x60 是什么颜色，返回 (名称, 占比)"""
    h, w = frame.shape[:2]
    cx, cy = w // 2, h // 2
    roi = frame[cy - 30:cy + 30, cx - 30:cx + 30]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

    best_name, best_ratio = None, 0.0
    for name, ranges in HSV_RANGES.items():
        mask = None
        for lo, hi in ranges:
            m = cv2.inRange(hsv, np.array(lo), np.array(hi))
            mask = m if mask is None else cv2.bitwise_or(mask, m)
        ratio = cv2.countNonZero(mask) / float(mask.size)
        if ratio > best_ratio:
            best_name, best_ratio = name, ratio

    if best_ratio > 0.3:
        return best_name, best_ratio
    return None, best_ratio


# ===== 二维码 =====
def decode_qr(frame):
    """解图里所有二维码，返回文本列表（可能为空）"""
    detector = cv2.QRCodeDetector()
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    texts = []

    # 先试多码接口
    ok, infos, points, _ = detector.detectAndDecodeMulti(gray)
    if ok and infos is not None:
        for t in infos:
            if t:
                texts.append(t)

    # 没结果再退回单码接口
    if not texts:
        text, pts, _ = detector.detectAndDecode(gray)
        if text:
            texts.append(text)

    return texts
    
    
# ===== AprilTag =====
ARUCO_FAMILIES = {
    "16h5":  cv2.aruco.DICT_APRILTAG_16H5,
    "25h9":  cv2.aruco.DICT_APRILTAG_25H9,
    "36h11": cv2.aruco.DICT_APRILTAG_36H11,
}


def detect_apriltag(frame, family="36h11"):
    """检测 AprilTag，返回 [(id, corners), ...]，没有则返回空列表"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_FAMILIES[family])
    params = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(dictionary, params)

    corners, ids, rejected = detector.detectMarkers(gray)
    if ids is None:
        return []

    results = []
    for i, tag_id in enumerate(ids.flatten()):
        results.append((int(tag_id), corners[i].reshape(4, 2)))
    return results
    
    
# ===== OCR 文字 =====
def read_text_ocr(frame):
    """先裁出白色靶标，再放大 OCR"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # ① 找最亮的白色区域（靶标）
    _, white = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)
    contours, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    pad = gray
    if contours:
        c = max(contours, key=cv2.contourArea)
        if cv2.contourArea(c) > 500:
            x, y, w, h = cv2.boundingRect(c)
            pad = gray[y:y + h, x:x + w]

    # ② 二值化
    _, binary = cv2.threshold(pad, 0, 255,
                              cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    # ③ 放大 + 加白边
    big = cv2.resize(binary, None, fx=3.0, fy=3.0,
                     interpolation=cv2.INTER_CUBIC)
    big = cv2.copyMakeBorder(big, 20, 20, 20, 20,
                             cv2.BORDER_CONSTANT, value=255)

    # ④ OCR
    cfg = "--psm 7 -c tessedit_char_whitelist=ABCDEFGHIJKLMNOPQRSTUVWXYZ"
    text = pytesseract.image_to_string(big, lang="eng", config=cfg)

    return "".join(ch for ch in text.upper() if ch.isalpha())
    
    
# ===== matchTemplate识别 =====
class PadMatcher:
    """白板裁剪 + 多尺度归一化 + 模板匹配（适合俯视正视场景）"""

    NAMES = ("doubao", "qianwen", "pangu")
    SIZE  = 128          # 统一归一化尺寸

    def __init__(self, tpl_dir):
        self.tpls = {}
        for name in self.NAMES:
            path = os.path.join(tpl_dir, name + ".png")
            img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            if img is None:
                print("[PadMatcher] 读不到模板:", path)
                continue
            self.tpls[name] = cv2.resize(img, (self.SIZE, self.SIZE),
                                         interpolation=cv2.INTER_AREA)
        print("[PadMatcher] 模板:", list(self.tpls.keys()))

    # ---------- 找画面里的白色方形板 ----------
    def _find_pads(self, frame, min_area=3000):
        """用"饱和度"找有色板子（地面是灰的，S≈0）"""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 有色区域：饱和度 > 60，亮度 > 50
        mask = cv2.inRange(hsv, (0, 60, 50), (180, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        rois = []
        for c in cnts:
            if cv2.contourArea(c) < min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            if h == 0 or not (0.65 < w / float(h) < 1.55):
                continue
            rois.append((x, y, w, h))
        rois.sort(key=lambda r: -r[2] * r[3])
        return rois

    # ---------- 主接口：与原来一致 ----------
    def match(self, frame, min_inliers=45, ratio=0.75):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        out = []

        for (x, y, w, h) in self._find_pads(frame)[:3]:
            roi = gray[y:y + h, x:x + w]
            if roi.size == 0:
                continue
            r = cv2.resize(roi, (self.SIZE, self.SIZE),
                           interpolation=cv2.INTER_AREA)

            scores = {}
            for name, tpl in self.tpls.items():
                res = cv2.matchTemplate(r, tpl, cv2.TM_CCOEFF_NORMED)
                scores[name] = float(res.max())

            ranked = sorted(scores.items(), key=lambda kv: kv[1], reverse=True)
            if not ranked:
                continue
            best, bs = ranked[0]
            second = ranked[1][1] if len(ranked) > 1 else 0.0

            # 分数不够 或 与第二名差距太小 → 拒识
            if bs * 100 < min_inliers:
                continue
            if (bs - second) < 0.05:
                continue

            out.append({
                "name":     best,
                "uv":       (x + w / 2.0, y + h / 2.0),
                "inliers":  int(bs * 100),     # 兼容原字段：分数×100
                "width_px": float(w),          # 板子像素宽（伺服用）
                "scores":   scores,
            })

        return sorted(out, key=lambda d: d["inliers"], reverse=True)    
    
    
class PadYolo:
    """3 类 YOLO 检测 pad，接口与 PadMatcher 一致"""

    NAMES = ("doubao", "qianwen", "pangu")

    def __init__(self, weights_path, conf=0.25):
        from ultralytics import YOLO
        self.model = YOLO(weights_path)
        self.conf = conf
        print("[PadYolo] 模型:", weights_path)

    def match(self, frame, min_inliers=25, ratio=0.75):
        """返回 [{'name','uv','inliers','width_px'}]，inliers = conf×100"""
        res = self.model(frame, conf=self.conf, imgsz=320, verbose=False)
        boxes = res[0].boxes
        out = []
        if boxes is None or len(boxes) == 0:
            return out

        for i in range(len(boxes)):
            b = boxes[i]
            x1, y1, x2, y2 = b.xyxy[0].tolist()
            score = float(b.conf[0])
            cls_id = int(b.cls[0])
            if score * 100 < min_inliers:
                continue
            out.append({
                "name":     self.NAMES[cls_id] if cls_id < len(self.NAMES) else str(cls_id),
                "uv":       ((x1 + x2) / 2.0, (y1 + y2) / 2.0),
                "inliers":  int(score * 100),
                "width_px": float(x2 - x1),
                "scores":   {self.NAMES[cls_id]: score},
            })
        return sorted(out, key=lambda d: d["inliers"], reverse=True)    
    
