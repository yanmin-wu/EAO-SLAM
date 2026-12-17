#!/usr/bin/env python3
"""Summarise an EAO-SLAM demo run (replication helper).

* Keyframe trajectory vs. TUM ground truth: absolute trajectory error (RMSE)
  after a 7-DoF (Sim3, Umeyama) alignment, since monocular SLAM has no scale.
* Object map: number of objects per YOLO (COCO) class.

Usage: evaluate.py <KeyFrameTrajectory.txt> <groundtruth.txt> <objects.txt>
Prints "[demo] RESULT: PASS" when the run tracked, built keyframes and kept objects.
"""
import collections
import sys

import numpy as np

COCO = (
    "person bicycle car motorbike aeroplane bus train truck boat traffic_light fire_hydrant "
    "stop_sign parking_meter bench bird cat dog horse sheep cow elephant bear zebra giraffe "
    "backpack umbrella handbag tie suitcase frisbee skis snowboard sports_ball kite "
    "baseball_bat baseball_glove skateboard surfboard tennis_racket bottle wine_glass cup "
    "fork knife spoon bowl banana apple sandwich orange broccoli carrot hot_dog pizza donut "
    "cake chair sofa pottedplant bed diningtable toilet tvmonitor laptop mouse remote "
    "keyboard cell_phone microwave oven toaster sink refrigerator book clock vase scissors "
    "teddy_bear hair_drier toothbrush"
).split()


def load(path):
    rows = []
    with open(path) as handle:
        for line in handle:
            if line.strip() and not line.startswith("#"):
                rows.append([float(v) for v in line.split()])
    return np.array(rows)


def associate(est, gt, max_dt=0.02):
    pairs = []
    for i, t in enumerate(est[:, 0]):
        j = int(np.argmin(np.abs(gt[:, 0] - t)))
        if abs(gt[j, 0] - t) < max_dt:
            pairs.append((i, j))
    return pairs


def umeyama(src, dst):
    """Return s, R, t minimising |dst - (s R src + t)|."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T @ xs / len(src)
    u, d, vt = np.linalg.svd(cov)
    sign = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        sign[2, 2] = -1
    rot = u @ sign @ vt
    scale = np.trace(np.diag(d) @ sign) / xs.var(0).sum()
    return scale, rot, mu_d - scale * rot @ mu_s


def main():
    kf_path, gt_path, obj_path = sys.argv[1:4]
    ok = True

    est, gt = load(kf_path), load(gt_path)
    print(f"[demo] keyframes in trajectory: {len(est)}")
    if len(est) >= 3:
        pairs = associate(est, gt)
        src = est[[i for i, _ in pairs], 1:4]
        dst = gt[[j for _, j in pairs], 1:4]
        scale, rot, trans = umeyama(src, dst)
        err = dst - (scale * (rot @ src.T).T + trans)
        rmse = float(np.sqrt((err ** 2).sum(1).mean()))
        length = float(np.linalg.norm(np.diff(dst, axis=0), axis=1).sum())
        print(f"[demo] ATE (Sim3-aligned keyframes, {len(pairs)} matched): RMSE {rmse:.4f} m, "
              f"max {np.linalg.norm(err, axis=1).max():.4f} m, GT path length {length:.2f} m, scale {scale:.3f}")
    else:
        print("[demo] too few keyframes for ATE")
        ok = False

    objs = load(obj_path).reshape(-1, 11)
    counts = collections.Counter(COCO[int(c)] if 0 <= int(c) < len(COCO) else str(int(c))
                                 for c in objs[:, 1])
    print(f"[demo] objects in map: {len(objs)}  " + ", ".join(f"{k}={v}" for k, v in sorted(counts.items())))
    for row in objs:
        name = COCO[int(row[1])] if 0 <= int(row[1]) < len(COCO) else str(int(row[1]))
        print(f"[demo]   obj {int(row[0]):2d} {name:12s} obs={int(row[2]):3d} pts={int(row[3]):4d} "
              f"center=({row[4]:+.2f},{row[5]:+.2f},{row[6]:+.2f}) size=({row[7]:.2f},{row[8]:.2f},{row[9]:.2f})")
    if len(objs) == 0:
        ok = False

    print("[demo] RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
