"""Quality checks for rendered views: horizon, frame-to-frame roll jitter, seam stability, comparison with a reference.

All measurements work on the finished mp4 (and, for the seam, on the work folder of the render). Numbers and the norms
below come from the 60 s test minute of the X5 clip used during development (view 45 deg right, Pannini 150 deg, 30 fps):

* roll jitter: std of frame-to-frame rotation of the background in the top 300 rows of a 960x540 frame
  (LK points + estimateAffinePartial2D). Engine v8 about 0.054 deg, Insta360 Studio export of the same view 0.071 deg;
* roll jumps > 1 deg between neighbouring frames: 0 of 898 for both;
* seam: constant mismatch of the two lenses on the distant background 0.3 px since v7 (15-20 px before the lens geometry
  was read correctly), measured on matched background points during development; ``check seam`` prints the median flow
  between the lenses in the seam strip (includes near objects) and per-frame seam motion for before/after comparison;
* tilt by vertical lines (trunks, poles), 1 s window: sanity check only, the meter itself is noisy (+-1 deg).
"""
import json
import math
import os
import subprocess

import numpy as np
import cv2

from . import _ff

FPS = 30000 / 1001
NORMS = {
    "roll_std_deg": 0.07,          # frame-to-frame roll jitter, deg (engine v8 about 0.054, Studio export 0.071)
    "roll_jumps_gt1": 0,           # frames with |roll step| > 1 deg
}
# Seam numbers are printed for before/after comparison, without pass/fail: since v8 rows with near objects follow
# the frame's own flow on purpose, so they depend on how much of the clip has a person on the seam.
SEAM_REFERENCE = {                 # engine v8, development minute, view 45 deg right: (+90 seam, -90 seam)
    "seam_flow_median_px": (3.5, 4.2),   # median flow between the lenses in the middle of the strip, px of the strip (12 px/deg); v6: 24 and 55
    "seam_shift_px": (1.65, 3.1),        # second-lens image shift per frame; v6: 0.27 and 0.29 (smoothed through near objects)
    "seam_jump_deg": (0.11, 0.12),       # seam line jump per frame, deg of longitude
    "tilt_abs_median_deg": 1.0,    # |tilt| by vertical lines, median over the video
}


def frames(path, w, h, n=0):
    cmd = [_ff.ffmpeg_path(), "-v", "error", "-threads", os.environ.get("ENG_THREADS", "1"), "-i", path] + (["-frames:v", str(n)] if n else []) + \
          ["-vf", f"scale={w}:{h}", "-f", "rawvideo", "-pix_fmt", "gray", "-"]
    pr = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    try:
        while True:
            raw = pr.stdout.read(w * h)
            if len(raw) < w * h:
                break
            yield np.frombuffer(raw, np.uint8).reshape(h, w)
    finally:
        if pr.poll() is None:
            pr.kill()


def _step(prev, cur):
    p0 = cv2.goodFeaturesToTrack(prev, 400, 0.01, 8)
    if p0 is None or len(p0) <= 20:
        return None
    p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, cur, p0, None, winSize=(21, 21), maxLevel=3)
    ok = st.ravel() == 1
    if ok.sum() < 10:
        return None
    M, inl = cv2.estimateAffinePartial2D(p0[ok], p1[ok], method=cv2.RANSAC, ransacReprojThreshold=1.5)
    if M is None:
        return None
    return math.degrees(math.atan2(M[1, 0], M[0, 0])), float(M[0, 2]), float(M[1, 2])


def sway(path, n=0, fov=150.0):
    """Frame-to-frame rotation of the background (top of the frame): roll jitter, roll jumps, roll rate, yaw jerks."""
    W, H = 960, 540
    prev, rows = None, []
    for im in frames(path, W, H, n):
        top = im[:300]
        if prev is not None:
            r = _step(prev, top)
            rows.append(r if r is not None else (np.nan, np.nan, np.nan))
        prev = top
    if not rows:
        raise SystemExit("no frames read from " + path)
    a = np.array(rows, float)
    roll = a[:, 0]; ok = ~np.isnan(roll)
    pxdeg = W / fov
    yaw_rate = np.nan_to_num(a[:, 1]) / pxdeg * FPS
    ys = np.convolve(yaw_rate, np.ones(5) / 5, "same")
    return {"video": os.path.basename(path), "pairs": int(len(a)), "measured": int(ok.sum()),
            "roll_std_deg": round(float(np.nanstd(roll)), 4),
            "roll_jumps_gt1": int((np.abs(roll[ok]) > 1).sum()),
            "roll_rate_rms_deg_s": round(float(np.sqrt(np.nanmean((roll * FPS) ** 2))), 3),
            "yaw_acc_p99_deg_s2": round(float(np.percentile(np.abs(np.gradient(ys) * FPS), 99)), 1),
            "per_frame_roll_deg": [None if not np.isfinite(x) else round(float(x), 4) for x in roll]}


def _wmed(ds, ws):
    o = np.argsort(ds); c = np.cumsum(np.asarray(ws)[o])
    return float(np.asarray(ds)[o][np.searchsorted(c, c[-1] / 2)])


def tilt(path, n=0, half=15):
    """Tilt of the frame by nearly vertical line segments (LSD) in the top 60 % of the frame, pooled over +-half frames.
    Positive: the top of verticals leans right (frame rotated clockwise)."""
    W, H = 640, 360
    lsd = cv2.createLineSegmentDetector()
    per = []
    for g in frames(path, W, H, n):
        g = g[:int(H * 0.6)]
        L = lsd.detect(g)[0]
        fr = []
        for x1, y1, x2, y2 in (L.reshape(-1, 4).tolist() if L is not None else []):
            if y1 > y2:
                x1, y1, x2, y2 = x2, y2, x1, y1
            d = math.degrees(math.atan2(x1 - x2, y2 - y1)); ln = math.hypot(x2 - x1, y2 - y1)
            if abs(d) < 18 and ln > 0.07 * H:
                fr.append((d, ln, (x1 + x2) / 2 / W))
        per.append(fr)
    res = []
    for k in range(len(per)):
        pool = [l for fr in per[max(0, k - half):k + half + 1] for l in fr]
        if len(pool) < 20:
            res.append(None); continue
        A = np.array(pool); left = A[A[:, 2] < 1 / 3]; right = A[A[:, 2] > 2 / 3]
        if len(left) >= 12 and len(right) >= 12:
            res.append((_wmed(left[:, 0], left[:, 1]) + _wmed(right[:, 0], right[:, 1])) / 2)
        else:
            res.append(_wmed(A[:, 0], A[:, 1]))
    v = np.array([x for x in res if x is not None])
    out = {"video": os.path.basename(path), "frames": len(res), "measured": int(len(v))}
    if len(v):
        out.update({"tilt_abs_median_deg": round(float(np.median(np.abs(v))), 3), "tilt_median_signed_deg": round(float(np.median(v)), 3),
                    "tilt_p95_abs_deg": round(float(np.percentile(np.abs(v), 95)), 3), "share_over_1deg": round(float((np.abs(v) > 1).mean()), 4)})
    return out


def seam(work, view="right"):
    """Seam stability from the render work folder (<view>_seam5_c+90.npz / c-90.npz, written by seam mode cut5)."""
    out = {}
    for c in ("+90", "-90"):
        p = os.path.join(work, f"{view}_seam5_c{c}.npz")
        if not os.path.exists(p):
            continue
        Z = np.load(p)
        has = Z["has"].astype(bool); warp = Z["warp"].astype(np.float32); path = Z["path"].astype(np.float32); ppd = float(Z["ppd"])
        w = warp[:, 0]; w = w[np.isfinite(w)]
        jumps = []
        for k in range(1, len(path)):
            if has[k] and has[k - 1]:
                d = np.abs(path[k] - path[k - 1]); d = d[np.isfinite(d)]
                if len(d):
                    jumps.append(float(d.mean()) / ppd)
        S = Z["S"].astype(np.float32); core = float(Z["core"]); fb = float(Z["fb"]) if "fb" in Z.files else float(Z["B"])
        w2 = S.shape[1]; cols = np.abs(-fb + (np.arange(w2) + 0.5) * (2 * fb / w2)) <= core          # middle +-core of the flow strip
        static = float(np.nanmedian(np.hypot(S[:, cols, 0], S[:, cols, 1]))) if cols.any() else None
        out[c] = {"frames_with_seam": int(has.sum()),
                  "seam_flow_median_px": round(static, 3) if static is not None else None,
                  "seam_shift_px": round(float(w.mean()), 3) if len(w) else None,
                  "seam_shift_p95_px": round(float(np.percentile(warp[:, 1][np.isfinite(warp[:, 1])], 95)), 3) if len(w) else None,
                  "seam_jump_deg": round(float(np.mean(jumps)), 4) if jumps else None}
    if not out:
        raise SystemExit(f"no seam files in {work} (seam data is written only in seam mode cut5 when a seam is in view)")
    return out


def verdict(name, value, norm, lower_is_better=True):
    if value is None:
        return f"{name}: n/a"
    ok = value <= norm if lower_is_better else value >= norm
    return f"{name}: {value} ({'OK' if ok else 'OVER'} norm {norm})"


def report_sway(r):
    return [verdict("roll jitter std, deg/frame", r["roll_std_deg"], NORMS["roll_std_deg"]),
            verdict("roll jumps > 1 deg, frames", r["roll_jumps_gt1"], NORMS["roll_jumps_gt1"]),
            f"roll rate rms, deg/s: {r['roll_rate_rms_deg_s']}", f"yaw jerk p99, deg/s^2: {r['yaw_acc_p99_deg_s2']}"]


def compare(ours, ref, n=0, fov=150.0):
    """Same measurements on our render and on a reference video of the same view (for example an Insta360 Studio export)."""
    a, b = sway(ours, n, fov), sway(ref, n, fov)
    ta, tb = tilt(ours, n), tilt(ref, n)
    keys = ("roll_std_deg", "roll_jumps_gt1", "roll_rate_rms_deg_s", "yaw_acc_p99_deg_s2")
    return {"ours": {k: a[k] for k in keys} | {k: ta.get(k) for k in ("tilt_abs_median_deg", "share_over_1deg")},
            "reference": {k: b[k] for k in keys} | {k: tb.get(k) for k in ("tilt_abs_median_deg", "share_over_1deg")}}


def save(obj, path):
    if path:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(obj, f, ensure_ascii=False, indent=1)
