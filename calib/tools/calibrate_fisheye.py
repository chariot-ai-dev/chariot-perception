#!/usr/bin/env python3
"""calibrate_fisheye.py SOURCE [SOURCE ...] --board 9x6 --square 0.04 --out LENS.json [--rectified OUT.png]

A camera's fisheye calibration (Kannala-Brandt, OpenCV's fisheye model: the one calib/fisheye.hh uses) from a checkerboard
moved through the whole view, corners and edges included, tilted and close.
SOURCE: a clip (every --every-th frame is tried) or a directory of images (*.png, *.jpg: every image). Several are fitted
jointly. --board: INNER corners, columns x rows, all of them in view. --square: metres.
LENS.json: a block for "lenses" in calib/lenses.json, always "provisional": true (accepting it is a person's decision),
plus the errors per view. --rectified: a sample frame beside its 384 x 288, 100 deg view.
Needs the packages of requirements.txt."""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np


def frames_of(src, every):
    if os.path.isdir(src):
        for f in sorted(glob.glob(os.path.join(src, "*.png")) + glob.glob(os.path.join(src, "*.jpg"))):
            img = cv2.imread(f)
            if img is not None:
                yield img
        return
    cap, n = cv2.VideoCapture(src), -1
    while True:
        ok, frame = cap.read()
        if not ok:
            return
        n += 1
        if n % every == 0:
            yield frame


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sources", nargs="+")
    ap.add_argument("--board", default="9x6")
    ap.add_argument("--square", type=float, default=0.04)
    ap.add_argument("--out", required=True)
    ap.add_argument("--rectified")
    ap.add_argument("--every", type=int, default=5, help="of a clip, try every N-th frame")
    ap.add_argument("--max-views", type=int, default=40)
    a = ap.parse_args()
    cols, rows = map(int, a.board.lower().split("x"))
    objp = np.zeros((1, cols * rows, 3), np.float64)
    objp[0, :, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * a.square
    found, size, tried, sample, best = [], None, 0, None, 1e9
    for frame in (f for src in a.sources for f in frames_of(src, a.every)):
        g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if size and size != g.shape[::-1]:
            sys.exit("the images differ in size: %s and %s" % (size, g.shape[::-1]))
        size = g.shape[::-1]
        tried += 1
        ok, c = cv2.findChessboardCornersSB(g, (cols, rows), flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if ok:
            found.append(c.reshape(1, -1, 2).astype(np.float64))
            off = np.hypot(*(c.reshape(-1, 2).mean(0) - np.array(size) / 2))
            if off < best:
                sample, best = frame, off
    if len(found) < 8:
        sys.exit("only %d views with the board in %d frames tried: at least 8 are needed (is --board the inner corner count?)" % (len(found), tried))
    W, H = size
    if any(not os.path.isdir(s) for s in a.sources):       # a clip repeats itself: at most 2 views per cell of a 6 x 5 grid
        cells, views = {}, []
        for c in found:
            m = c[0].mean(0)
            key = (int(m[0] / W * 6), int(m[1] / H * 5))
            cells[key] = cells.get(key, 0) + 1
            if cells[key] <= 2:
                views.append(c)
    else:                                                  # a set of images is chosen already
        views = list(found)
    views = views[:a.max_views]
    flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
    crit = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-9)
    for _ in range(3):                                     # views with large errors go, then the fit is repeated
        rms, K, D, rv, tv = cv2.fisheye.calibrate([objp] * len(views), views, (W, H), np.zeros((3, 3)), np.zeros((4, 1)), flags=flags, criteria=crit)
        errs = []
        for c, r, t in zip(views, rv, tv):
            p, _ = cv2.fisheye.projectPoints(objp, r, t, K, D)
            errs.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - c.reshape(-1, 2)) ** 2, -1)))))
        good = [e <= max(3 * np.median(errs), 0.5) for e in errs]
        if all(good) or sum(good) < 8:
            break
        views = [v for v, g in zip(views, good) if g]
    corners = np.concatenate([c[0] for c in views])
    und = cv2.fisheye.undistortPoints(corners.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    max_theta = float(np.degrees(np.arctan(np.hypot(und[:, 0], und[:, 1])).max()))
    coverage = len({(int(x / W * 8), int(y / H * 6)) for x, y in corners}) / 48.0
    k = [float(v) for v in D.ravel()]
    lens = dict(provisional=True, width=W, height=H, fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]),
                k1=k[0], k2=k[1], k3=k[2], k4=k[3], max_theta_deg=round(max_theta, 1),
                method="checkerboard %d x %d inner corners, %.2f mm; %d views, rms %.2f px, corners in %.0f %% of the image"
                       % (cols, rows, 1000 * a.square, len(views), rms, 100 * coverage))
    with open(a.out, "w") as f:
        json.dump(dict(lens=lens, rms_px=float(rms), views=len(views), found=len(found), tried=tried, coverage=round(coverage, 2),
                       view_errors_px=[round(e, 3) for e in errs]), f, indent=1)
    print(lens["method"])
    print("valid to %.1f deg off axis: beyond it the model is extrapolated" % max_theta)
    if max_theta < 65 or coverage < 0.6:
        print("WARNING: thin coverage: record again with the board in the corners and at the edges of the image")
    if a.rectified:
        ow, oh = 384, 288
        f = (ow / 2) / np.tan(np.radians(50))
        P = np.array([[f, 0, ow / 2], [0, f, oh / 2], [0, 0, 1]])
        m1, m2 = cv2.fisheye.initUndistortRectifyMap(K, D, np.eye(3), P, (ow, oh), cv2.CV_16SC2)
        cv2.imwrite(a.rectified, np.hstack([cv2.resize(sample, (int(W * oh / H), oh)), cv2.remap(sample, m1, m2, cv2.INTER_LINEAR)]))


if __name__ == "__main__":
    main()
