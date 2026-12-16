"""单张赛题照片的平面投影敏感性测试。只输出数值，不写图像、不连接设备。

python3 docs/validation/reddot_photo_sweep.py <原始jpg> [--scale 1] [--scene]
"""
import argparse
import csv
import hashlib
import math
import sys
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "sim/stubs"), str(ROOT)]
from vb09.flight.steps.patrol import PatrolObserve
from vb09.perception.reddot.config import DotConfig
from vb09.perception.reddot.detect import DotDetectorCore
from vb09.perception.reddot.locate import DotLocator
from vb09.perception.reddot.wire import frame_from_msg, frame_to_msg
from vb09.perception.stereo_rig import StereoRig

SHA = "ea2fe18a50d1e9f4d3e235e4da0ddbe876f90efe55b56f3b9859ec742de22227"
N_FRAMES = 6


def evaluate(image, scale, scene, quality, trials, all_distances=False, diameters=(11, 15, 20)):
    # Crop in sensor coordinates only to reduce computation. Keep the f and B of the real rig.
    calib = StereoRig.from_file(str(ROOT / "stereo_calib.yaml"), (1920, 1080), scale)
    f, B = calib.f, calib.B
    cfg = DotConfig()
    if scene:
        patch = image
        u0, v0 = 1477.2, 1540.7
    else:
        patch = image[1400:1682, 1316:1639]
        u0, v0 = 161.2, 140.7
    for z in (range(1, 11) if all_distances else (3, 5, 8, 10)):
        # Scene uses the whole photograph, assuming the dot to be 11 cm in that variant.
        half = (320 if z == 3 else 192) if scene else {1: 176, 2: 96}.get(z, 64)
        n = int(2 * half * scale)
        det = DotDetectorCore(SimpleNamespace(f=f, cx=n, cy=n, B=B), cfg)
        for cm in ((11,) if scene else diameters):
            for ang in (0, 30, 45, 55, 60, 70):
                stats = Counter()
                for k in range(trials):
                    theta = math.radians(ang if k % 2 == 0 else -ang)
                    co, si = math.cos(theta), math.sin(theta)
                    # Approximate the source dot as a frontal disk, normalizing its observed axes.
                    a, b = cm / 100 / 169.1, cm / 100 / 173.9
                    plane = np.array([[a, 0., -a*u0], [0., b, -b*v0], [0., 0., 1.]])
                    loc = DotLocator(cfg, f, np.eye(3))
                    rng = np.random.RandomState(1600 + k)
                    fired, wrong = False, False
                    for j in range(N_FRAMES):
                        t = 100 + j / 15
                        # 4x4 subpixel starting positions, small sensor-plane jitter.
                        dx, dy = np.array([k % 4, (k // 4) % 4]) / 4 + rng.normal(0, .15, 2)
                        u, v = n + dx, n + dy
                        # Perspective moves the projected ellipse center away from the
                        # projection of the physical center, especially for 20 cm at 1 m.
                        radius = cm / 200
                        center = u - f*co*si*radius**2 / (z*z - (si*radius)**2)
                        # Integrate over a 2x2 grid of each full-resolution sensor pixel.
                        factor = 2 / scale
                        K = np.array([[factor*f, 0, (u+.5)*factor-.5],
                                      [0, factor*f, (v+.5)*factor-.5], [0, 0, 1.]])
                        def sample(base):
                            H = K @ np.array([[co, 0., -base], [0., 1., 0.], [si, 0., z]]) @ plane
                            buf = cv2.warpPerspective(patch, H, (8*half, 8*half),
                                                      flags=cv2.INTER_LINEAR,
                                                      borderValue=(188, 182, 179))
                            return cv2.resize(buf, (4*half, 4*half), interpolation=cv2.INTER_AREA)
                        pair = np.hstack([sample(0.), sample(B)])
                        ok, encoded = cv2.imencode(".jpg", pair, [cv2.IMWRITE_JPEG_QUALITY, quality])
                        assert ok
                        flag = cv2.IMREAD_COLOR if scale == 1 else cv2.IMREAD_REDUCED_COLOR_2
                        left, right = np.hsplit(cv2.imdecode(encoded, flag), 2)
                        fr = frame_from_msg(frame_to_msg(det.process(left, right, t)))
                        near = [c for c in fr.cands if math.hypot(c.u-center, c.v-v) < 2.5]
                        if near:
                            obs, reason = loc._obs(near[0])
                            if obs is None:
                                stats[reason] += 1
                            elif obs["Zst"] is not None:
                                stats["stereo"] += 1
                            else:
                                stats["mono"] += 1
                        else:
                            stats["pre"] += 1
                        # Identity is in the rectified camera frame. No pose noise or yaw sweep.
                        pose = np.eye(4)
                        loc.update(fr, pose, t)
                        status = dict(loc.extra(fr, pose), t=t, pose="ok", sim=False)
                        ctx = SimpleNamespace(gate_in=SimpleNamespace(latest=lambda: (status, 0.)))
                        ids = set()
                        PatrolObserve._observe(ctx, t+.2, 100., set(), ids)
                        for c in status["cands"]:
                            if c["id"] in ids:
                                if math.hypot(c["uv"][0]-center, c["uv"][1]-v) < 2.5:
                                    fired = True
                                else:
                                    wrong = True
                    stats["review"] += int(fired)
                    stats["extra"] += int(wrong)
                yield [z, cm, ang, trials*N_FRAMES, stats["stereo"], stats["mono"],
                       trials, stats["review"], stats["extra"], stats["pre"],
                       stats["fill"], stats["circ"], stats["axr"], stats["size"],
                       stats["mono_weak"], stats["red"]]


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("photo", type=Path)
    ap.add_argument("--scale", type=float, default=.5, choices=(.5, 1.))
    ap.add_argument("--scene", action="store_true")
    ap.add_argument("--all-distances", action="store_true", help="中心纸片按 1–10 m 逐米扫描")
    ap.add_argument("--quality", type=int, default=90, choices=range(1, 101), metavar="Q")
    args = ap.parse_args()
    if args.scene and args.all_distances:
        ap.error("带外环的场景固定评估 3、5、8 和 10 m")
    if hashlib.sha256(args.photo.read_bytes()).hexdigest() != SHA:
        ap.error("本算例只适用记录中的原始照片及其像素坐标")
    cv2.setNumThreads(1)
    im = cv2.imread(str(args.photo))
    output = csv.writer(sys.stdout)
    output.writerow("m,cm,angle,frames,stereo,mono,trials,review,extra,pre,fill,circ,axr,size,mono_weak,red".split(","))
    for row in evaluate(im, args.scale, args.scene, args.quality, 16, args.all_distances):
        output.writerow(row)
        sys.stdout.flush()
