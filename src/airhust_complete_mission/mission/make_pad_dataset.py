#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""为三块 pad 合成 3 类 YOLO 训练集（抠掉白角，贴到灰底）"""

import os
import random

import cv2
import numpy as np
import albumentations as A

HERE = os.path.dirname(os.path.abspath(__file__))
TEMPLATE_DIR = os.path.join(HERE, "templates")
OUT_DIR = os.path.expanduser("~/pad_dataset")

NAMES = ["doubao", "qianwen", "pangu"]      # 类别顺序 = 标签 id
N_PER_CLASS = 200
CANVAS = 1000
IMG_SIZE = 416
WHITE_TH = 205                              # 近白阈值（抠背景用）

aug = A.Compose([
    A.Rotate(limit=180, border_mode=cv2.BORDER_CONSTANT, value=0, p=1.0),
    A.Perspective(scale=(0.02, 0.12), p=0.6),
    A.RandomBrightnessContrast(brightness_limit=0.3, contrast_limit=0.3, p=0.8),
    A.GaussNoise(p=0.3),
    A.MotionBlur(blur_limit=5, p=0.2),
    A.Resize(IMG_SIZE, IMG_SIZE),
], bbox_params=A.BboxParams(format="yolo", label_fields=["cls"],
                            min_visibility=0.3))


# ========== 抠白角 ==========
def pad_with_mask(png_bgr, white_th=205):
    """返回 (裁剪后的 pad, 干净的实心 mask)"""
    bright = (png_bgr.min(axis=2) >= white_th).astype(np.uint8) * 255
    fg = cv2.bitwise_not(bright)

    # ① 取最大轮廓，整块填充（补掉所有洞）
    cnts, _ = cv2.findContours(fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        h, w = png_bgr.shape[:2]
        return png_bgr, np.full((h, w), 255, np.uint8)

    c = max(cnts, key=cv2.contourArea)
    mask = np.zeros(png_bgr.shape[:2], np.uint8)
    cv2.drawContours(mask, [c], -1, 255, -1)

    # ② 略微外扩，避免边缘出现灰边
    mask = cv2.dilate(mask, np.ones((7, 7), np.uint8))

    # ③ 按轮廓裁出正方形区域（这样 bbox 正好等于目标大小）
    x, y, w, h = cv2.boundingRect(c)
    x = max(0, x - 5); y = max(0, y - 5)
    w = min(png_bgr.shape[1] - x, w + 10)
    h = min(png_bgr.shape[0] - y, h + 10)

    return png_bgr[y:y + h, x:x + w], mask[y:y + h, x:x + w]


def paste_with_mask(bg, pad, mask, x, y, w, h):
    """按 mask 把 pad 贴到 bg 上（只贴前景，四角保留灰底）"""
    p = cv2.resize(pad, (w, h), interpolation=cv2.INTER_AREA)
    m = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
    m3 = cv2.merge([m, m, m]).astype(np.float32) / 255.0
    roi = bg[y:y + h, x:x + w].astype(np.float32)
    bg[y:y + h, x:x + w] = (p.astype(np.float32) * m3 + roi * (1.0 - m3)).astype(np.uint8)


# ========== 随机背景（灰地面）==========
def random_bg(size):
    kind = random.choice(["solid", "noise", "gradient"])
    if kind == "solid":
        v = random.randint(95, 145)
        return np.full((size, size, 3), [v, v, v], np.uint8)
    if kind == "noise":
        img = np.random.randint(95, 145, (size, size, 3), np.uint8)
        return cv2.GaussianBlur(img, (9, 9), 0)
    v1, v2 = random.randint(95, 145), random.randint(95, 145)
    img = np.zeros((size, size, 3), np.uint8)
    for i in range(size):
        t = i / float(size)
        img[i, :] = int(v1 * (1 - t) + v2 * t)
    return img


def main():
    pads = {}
    for name in NAMES:
        p = os.path.join(TEMPLATE_DIR, name + ".png")
        img = cv2.imread(p)
        if img is None:
            raise SystemExit("读不到模板: " + p)
        pad, mask = pad_with_mask(img)
        pads[name] = (pad, mask)
        print("模板 %-8s size=%s 前景占比=%.1f%%"
              % (name, img.shape, 100.0 * (mask > 0).mean()))

    img_dir = os.path.join(OUT_DIR, "images")
    lbl_dir = os.path.join(OUT_DIR, "labels")
    os.makedirs(img_dir, exist_ok=True)
    os.makedirs(lbl_dir, exist_ok=True)

    idx = 0
    for cls_id, name in enumerate(NAMES):
        pad, mask = pads[name]
        for k in range(N_PER_CLASS):
            canvas = random_bg(CANVAS)

            s = random.uniform(0.18, 0.55)
            pw = max(32, int(pad.shape[1] * s))
            ph = max(32, int(pad.shape[0] * s))
            x = random.randint(0, CANVAS - pw)
            y = random.randint(0, CANVAS - ph)

            paste_with_mask(canvas, pad, mask, x, y, pw, ph)

            bbox = [(x + pw / 2.0) / CANVAS,
                    (y + ph / 2.0) / CANVAS,
                    pw / float(CANVAS),
                    ph / float(CANVAS)]

            out = aug(image=canvas, bboxes=[bbox], cls=[cls_id])
            if not out["bboxes"]:
                continue
            b = out["bboxes"][0]

            cv2.imwrite(os.path.join(img_dir, "%04d.jpg" % idx), out["image"])
            with open(os.path.join(lbl_dir, "%04d.txt" % idx), "w") as f:
                f.write("%d %.6f %.6f %.6f %.6f\n"
                        % (cls_id, b[0], b[1], b[2], b[3]))
            idx += 1
            if idx % 100 == 0:
                print("已生成 %d 张" % idx)

    with open(os.path.join(OUT_DIR, "data.yaml"), "w") as f:
        f.write("path: %s\ntrain: images\nval: images\nnames:\n" % OUT_DIR)
        for i, n in enumerate(NAMES):
            f.write("  %d: %s\n" % (i, n))

    print("完成: %d 张，数据集在 %s" % (idx, OUT_DIR))


if __name__ == "__main__":
    main()
