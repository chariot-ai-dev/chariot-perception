#!/usr/bin/env python3
"""The calibration tool against a drawn checkerboard seen through a lens whose numbers are known.
python3 calib/tools/test_calibrate_fisheye.py        (the packages of requirements.txt)"""
import json
import os
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 640, 480
TRUE = dict(fx=215.0, fy=212.0, cx=322.0, cy=237.5, k1=0.035, k2=-0.012, k3=0.004, k4=-0.0006)   # pixel centres at integers
COLS, ROWS, SQ = 9, 6, 0.04


def distort(m, th):
    t2 = th * th
    return th * (1 + t2 * (m["k1"] + t2 * (m["k2"] + t2 * (m["k3"] + t2 * m["k4"]))))


def rays(u, v):
    xd, yd = (u - TRUE["cx"]) / TRUE["fx"], (v - TRUE["cy"]) / TRUE["fy"]
    thd = np.hypot(xd, yd)
    grid = np.linspace(0, 1.75, 20000)                      # the inverse of theta_d, by table
    th = np.interp(thd, distort(TRUE, grid), grid)
    s = np.where(thd > 1e-9, np.sin(th) / np.maximum(thd, 1e-12), 1.0)
    return np.stack([xd * s, yd * s, np.cos(th)], -1)


def rot(rx, ry, rz):
    return cv2.Rodrigues(np.array([0, 0, rz]))[0] @ cv2.Rodrigues(np.array([0, ry, 0.0]))[0] @ cv2.Rodrigues(np.array([rx, 0.0, 0]))[0]


def render(R, t, r):
    denom = r @ R[:, 2]
    lam = (t @ R[:, 2]) / np.where(np.abs(denom) > 1e-9, denom, np.nan)
    P = r * lam[..., None] - t
    bx, by = P @ R[:, 0], P @ R[:, 1]
    i, j = np.floor(bx / SQ + 1), np.floor(by / SQ + 1)
    img = np.full(r.shape[:2], 90, np.float32)
    img[(lam > 0) & (bx > -2 * SQ) & (bx < (COLS + 1) * SQ) & (by > -2 * SQ) & (by < (ROWS + 1) * SQ)] = 235
    img[(lam > 0) & (i >= 0) & (i <= COLS) & (j >= 0) & (j <= ROWS) & ((i + j) % 2 == 0)] = 20
    return img


class Calibration(unittest.TestCase):
    def test_known_lens(self):
        u, v = np.meshgrid(np.arange(W, dtype=float), np.arange(H, dtype=float))
        sub = [rays(u + a, v + b) for a in (-0.25, 0.25) for b in (-0.25, 0.25)]
        rng = np.random.default_rng(3)
        with tempfile.TemporaryDirectory() as d:
            for k in range(48):
                az, el, dist = rng.uniform(-1, 1), rng.uniform(-0.7, 0.7), rng.uniform(0.35, 0.9)
                R = rot(rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8) + az * 0.8, rng.uniform(-0.6, 0.6))
                t = dist * np.array([np.sin(az) * np.cos(el), np.sin(el), np.cos(az) * np.cos(el)]) - R @ np.array([(COLS - 1) * SQ / 2, (ROWS - 1) * SQ / 2, 0])
                img = sum(render(R, t, r) for r in sub) / len(sub) + rng.normal(0, 2.0, (H, W))
                cv2.imwrite(os.path.join(d, "v%02d.png" % k), np.clip(img, 0, 255).astype(np.uint8))
            out = os.path.join(d, "lens.json")
            subprocess.run([sys.executable, os.path.join(HERE, "calibrate_fisheye.py"), d, "--board", "%dx%d" % (COLS, ROWS), "--square", str(SQ), "--out", out], check=True)
            with open(out) as f:
                got = json.load(f)
        m = got["lens"]
        self.assertTrue(m["provisional"])
        self.assertGreaterEqual(m["max_theta_deg"], 56.5)       # the corner of the 100 deg view is 56.1 deg off axis
        th, ph = np.meshgrid(np.linspace(0, np.radians(m["max_theta_deg"]), 200), np.linspace(-np.pi, np.pi, 360))
        x = [c["fx"] * distort(c, th) * np.cos(ph) + c["cx"] for c in (TRUE, m)]
        y = [c["fy"] * distort(c, th) * np.sin(ph) + c["cy"] for c in (TRUE, m)]
        seen = (x[0] >= 0) & (x[0] < W) & (y[0] >= 0) & (y[0] < H)
        worst = float(np.hypot(x[0] - x[1], y[0] - y[1])[seen].max())
        print("largest projection error to %.1f deg: %.2f px, rms %.3f px, %d views" % (m["max_theta_deg"], worst, got["rms_px"], got["views"]))
        self.assertLess(worst, 1.5)
        self.assertLess(got["rms_px"], 0.5)


if __name__ == "__main__":
    unittest.main()
