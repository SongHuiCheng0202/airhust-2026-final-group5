#!/usr/bin/env python3
"""用法: python3 make_real_sample.py <类别id> <图片1> [图片2 ...]
类别: doubao=0, qianwen=1, pangu=2
"""
import sys, os
import cv2
import numpy as np

DATASET = os.path.expanduser("~/pad_dataset")
imgs_dir = os.path.join(DATASET, "images")
lbl_dir = os.path.join(DATASET, "labels")
os.makedirs(imgs_dir, exist_ok=True)
os.makedirs(lbl_dir, exist_ok=True)

CLS = int(sys.argv[1])
paths = sys.argv[2:]
idx = 9000

for p in paths:
    frame = cv2.imread(p)
    if frame is None:
        print("读不到:", p); continue

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    bg = cv2.medianBlur(gray, 51)                 # 估计背景（灰地面）
    diff = cv2.absdiff(gray, bg)                  # 和背景的差异
    _, mask = cv2.threshold(diff, 20, 255, cv2.THRESH_BINARY)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        print("没找到目标:", p); continue
    c = max(cnts, key=cv2.contourArea)
    x, y, w, h = cv2.boundingRect(c)

    H, W = gray.shape
    cx, cy = (x + w / 2.0) / W, (y + h / 2.0) / H
    bw, bh = w / float(W), h / float(H)

    while os.path.exists(os.path.join(imgs_dir, "%04d.jpg" % idx)):
        idx += 1
    cv2.imwrite(os.path.join(imgs_dir, "%04d.jpg" % idx), frame)
    with open(os.path.join(lbl_dir, "%04d.txt" % idx), "w") as f:
        f.write("%d %.6f %.6f %.6f %.6f\n" % (CLS, cx, cy, bw, bh))

    # 存一张带框的预览，方便你检查
    vis = frame.copy()
    cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 0, 255), 2)
    cv2.imwrite("/tmp/real_check_%d.png" % idx, vis)

    print("ok %s → id=%d box=(%d,%d,%d,%d)" % (p, idx, x, y, w, h))
    idx += 1
