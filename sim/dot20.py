"""20 cm 红点离线场景。真值仅供成像和验收，任务只接收识别器输出。"""
import json
import math
import os
import pty
import sys
import time
from pathlib import Path
from queue import Queue

import cv2
import numpy as np
import rospy

from run_vision import CAM
from vb09.common.geom import quat_to_R
from vb09.perception.reddot.config import DotConfig
from vb09.perception.reddot.detect import DotDetectorCore
from vb09.perception.reddot.locate import DotLocator
from vb09.perception.reddot.wire import frame_from_msg, frame_to_msg
from vb09.perception.stereo_rig import StereoRig
from vision_bridge import GateOut, PoseBuffer, SelectInbox, make_T_BC

ROOT = Path(__file__).resolve().parents[1]


def direction(degrees):
    a = math.radians(degrees)
    return np.array([math.cos(a), math.sin(a), 0.])


# 起飞机头 25°。P1 第一档看见干扰点，左转 45° 后看见真点。
P1 = 1.2 * direction(25) + [0., 0., 1.5]
CENTER = P1 + 10 * direction(70)
DECOY = P1 + 6 * direction(10)


def disk(center, normal):
    # 水平法向的竖直圆片，直径只用于生成输入，不作为估计先验。
    t = np.linspace(0., 2*np.pi, 96, endpoint=False)[:, None]
    right = np.array([-normal[1], normal[0], 0.])
    return center + .10 * (np.cos(t)*right + np.sin(t)*[0., 0., 1.])


def render(rig, pose, disks):
    """已校正双目，不含相机畸变。留出真实画幅边界，让偏轴和出画影响检测。"""
    points = [(world - pose[:3, 3]) @ pose[:3, :3] @ rig.R1.T for world in disks]
    images = []
    for baseline in (0., rig.B):
        img = np.full((rig.size[1], rig.size[0], 3), 215, np.uint8)
        for p in points:
            if p[:, 2].min() < .3:
                continue
            uv = (p[:, :2] - [baseline, 0.]) * rig.f / p[:, 2:] + [rig.cx, rig.cy]
            poly = np.rint(uv * 256).astype(np.int32)
            cv2.fillConvexPoly(img, poly, (45, 38, 168), lineType=cv2.LINE_AA, shift=8)
        images.append(img)
    return images


class Scene:
    def __init__(self, normal, loss=False, follow=False, follow_loss=False):
        if Path(rospy.__file__).resolve() != ROOT / 'sim/stubs/rospy.py':
            raise RuntimeError('20 cm 场景只能运行在仓库内的 ROS 桩上')
        cv2.setNumThreads(1)
        self.rig = StereoRig.from_file(str(ROOT / 'stereo_calib.yaml'), (1920, 1080), .5)
        cfg = DotConfig()
        self.det = DotDetectorCore(self.rig, cfg)
        self.loc = DotLocator(cfg, self.rig.f, self.rig.R1)
        self.poses = PoseBuffer()
        self.inbox = SelectInbox('sim20')
        # 仅在进程内部模拟普通图传回包，沿用 run_sim 的消息口径。
        self.out = GateOut(False, cfg.lost_timeout)
        self.extrinsic = make_T_BC(CAM['cam_pitch_deg'], CAM['cam_roll_deg'], CAM['cam_yaw_deg'],
                                   [CAM['cam_x'], CAM['cam_y'], CAM['cam_z']])
        self.disks = [disk(DECOY, -direction(10)), disk(CENTER, normal)]
        self.queue = Queue()
        self.normal = np.array(normal)
        self.min_margin = math.inf
        self.loss = loss
        self.follow, self.follow_loss = follow, follow_loss
        self.follow_start, self.motion = None, []
        self.trace, self.following = [], False
        self.hidden = False
        self.reviews = []
        self.bound = []
        self.front = []
        self.sent = []
        self.last_state = None
        self.tty, slave = pty.openpty()
        sys.stdin = os.fdopen(slave)
        rospy.Subscriber('/mavros/local_position/pose', None, self.poses.add)
        rospy.Subscriber('/gate/select', None, self.inbox.on_msg)

    def capture(self, now, p, q):
        pose = np.eye(4)
        pose[:3, :3] = quat_to_R(*q)
        pose[:3, 3] = p
        disks = self.disks
        if self.follow_start is not None:
            elapsed = now - self.follow_start
            # 先静止锁定，再侧移 0.75m、远离 0.36m、升高 0.24m。中途遮挡。
            fraction = min(1., max(0., (elapsed - 1.) / 7.))
            center = CENTER + fraction * (.75 * direction(115) - .36 * self.normal + [0., 0., .24])
            self.hidden = elapsed >= 4. and (self.follow_loss or elapsed < 4.35)
            disks = [self.disks[0], disk(center, self.normal)]
            if elapsed <= 12.:
                self.motion.append((elapsed, list(p), center))
                self.trace.append(dict(t=round(elapsed, 3), position=np.round(p, 4).tolist(),
                                       quat_xyzw=np.round(q, 5).tolist(), target=center.round(4).tolist(),
                                       hidden=self.hidden, following=self.following))
        self.queue.put((now, pose @ self.extrinsic, [] if self.hidden else disks))

    def process(self):
        while not rospy.is_shutdown():
            item = self.queue.get()
            if item is None:
                return
            stamp, pose, disks = item
            left, right = render(self.rig, pose, disks)
            fr = frame_from_msg(frame_to_msg(self.det.process(left, right, stamp)))
            time.sleep(max(0., stamp + .2 - time.time()))
            body, why = self.poses.at(stamp)
            camera = body @ self.extrinsic if body is not None else None
            self.inbox.apply(self.loc, self.poses, self.extrinsic)
            self.loc.update(fr, camera, stamp)
            st = self.out.emit(fr, stamp, why, 200, extra=self.loc.extra(fr, camera))
            if st.get('published') and st['sel']['state'] == 'bound':
                self.bound.append((st['trk_id'], st['target'], st.get('D_trk')))

    def check_clearance(self, p, along):
        # 以机心为中心包住 56×56×22 cm 机体的球。只核对离散几何净空。
        radius = math.sqrt(.28**2 * 2 + .11**2)
        if abs(along) <= radius:
            radial = np.linalg.norm(p - CENTER - along * self.normal)
            self.min_margin = min(self.min_margin, .60 - radial - radius)

    def operator(self, data, veh):
        """在仿真独立伪终端输入，保留真实按键解析、超时和二次确认。"""
        patrol, gate = data.get('patrol') or {}, data.get('gate') or {}
        state, seg = patrol.get('state'), gate.get('seg')
        track = gate.get('track') or {}
        if self.follow and seg == 'hold' and self.follow_start is None:
            self.follow_start = time.time()
        self.following = (gate.get('dock') or {}).get('following', False)
        if self.loss and track.get('step') == 'approach' and np.linalg.norm(CENTER - veh.p) < 8.5:
            self.hidden = True
        if seg in ('hold', 'commit') and track.get('step') == 'locked' and 'g' not in self.sent:
            self.front.append((list(veh.p), veh.yaw))
        key = None
        if state == 'waiting' and not self.sent:
            key = 't'
        elif state == 'patrol_review' and seg == 'patrol_review':
            key = 'n\n' if patrol['sector_index'] == 1 else 'y\n'
        elif seg == 'commit':
            key = 'g'
        elif seg == 'manual' and 'y\n' in self.sent:
            key = 'l' if self.loss else 'j'
        if key != self.last_state:
            self.last_state, self.since = key, time.monotonic()
        if key and key not in self.sent and time.monotonic() - self.since >= (.9 if key == 't' else .6):
            if key.endswith('\n'):
                self.reviews.append((patrol['sector_index'], patrol['default_track_id']))
            os.write(self.tty, key.encode())
            self.sent.append(key)

    def verify(self, veh, telem, segs, dash):
        print('20cm 确认', self.reviews, '按键', self.sent, '绑定帧数', len(self.bound))
        assert [s for s, _ in self.reviews] == [1, 2], self.reviews
        rejected, accepted = (tid for _, tid in self.reviews)
        assert accepted != rejected
        assert any((m.get('patrol') or {}).get('state') == 'patrol_handoff'
                   and m['patrol'].get('track_id') == accepted for m in telem)
        assert self.bound and all(tid == accepted for tid, _, _ in self.bound)
        assert all(np.linalg.norm(CENTER - target) < np.linalg.norm(DECOY - target)
                   for _, target, _ in self.bound), '绑定位置跳向已拒绝的干扰点'
        assert np.linalg.norm(CENTER - self.bound[0][1]) < 1., self.bound[0]
        steps = [((m.get('gate') or {}).get('track') or {}).get('step') for m in telem]
        assert 'approach' in steps
        assert any(armed and pos[2] > 1.3 for _, pos, _, _, armed, _ in veh.log)
        assert veh.p[2] < .05
        if self.loss:
            assert any('没有有效估计' in (((m.get('gate') or {}).get('track') or {}).get('why') or '')
                       for m in telem)
            assert self.hidden and 'locked' not in steps and 'commit' not in segs and 'dash' not in segs
            assert self.sent == ['t', 'n\n', 'y\n', 'l'] and veh.cross is None
            return
        if self.follow:
            self.verify_follow(telem, veh, segs, steps)
            return
        assert 'refine' in steps and 'locked' in steps and self.front, (segs, self.bound[-1])
        assert steps.index('approach') < steps.index('refine') < steps.index('locked')
        assert any(d is not None and .18 < d < .22 for _, _, d in self.bound)
        p, yaw = self.front[-1]
        delta = p - CENTER
        along = float(delta @ self.normal)
        offset = np.linalg.norm(delta - along * self.normal)
        angle = math.degrees(math.atan2(offset, along))
        yaw_err = math.degrees(math.acos(np.clip(-direction(math.degrees(yaw)) @ self.normal, -1., 1.)))
        print('20cm 真值核验 距面 %.3fm 偏离法线 %.3fm 夹角 %.2f° 机头误差 %.2f°' %
              (along, offset, angle, yaw_err))
        assert angle < 5. and yaw_err < 5. and offset < .20
        if dash:
            assert self.sent == ['t', 'n\n', 'y\n', 'g']
            assert segs.index('commit') < segs.index('dash') < segs.index('brake')
            print('20cm 环面附近包围球最小余量 %.3fm' % self.min_margin)
            assert 0. < self.min_margin < .60
            assert veh.paper == 'torn' and math.hypot(*veh.cross[1:]) < .15 and veh.max_past > .6
        else:
            assert self.sent == ['t', 'n\n', 'y\n', 'j']
            assert 'hold' in segs and 'dash' not in segs and veh.cross is None
            assert abs(along - 3.) < .15

    def verify_follow(self, telem, veh, segs, steps):
        if os.environ.get('SIM_FOLLOW_TRACE') and not self.follow_loss:
            Path(os.environ['SIM_FOLLOW_TRACE']).write_text(json.dumps(self.trace), encoding='utf-8')
        assert 'refine' in steps and 'follow' in steps and 'dash' not in segs and veh.cross is None
        assert self.sent == ['t', 'n\n', 'y\n', 'j']
        holds = [g['dock'] for m in telem for g in [m.get('gate') or {}]
                 if g.get('seg') == 'hold' and (g.get('dock') or {}).get('follow')]
        active = [i for i, d in enumerate(holds) if d['following']]
        assert active and self.motion
        pause = next(i for i in range(active[0], len(holds)) if not holds[i]['following'])
        if self.follow_loss:
            assert active[-1] < pause and len(holds) > pause + 5
            assert all(d['S'] == holds[pause]['S'] for d in holds[pause:])
            assert any('未持续获得' in ((m.get('gate') or {}).get('why') or '') for m in telem)
            return
        assert active[-1] > pause and len(holds) - active[-1] < 3
        samples = [(t, np.array(p), c) for t, p, c in self.motion if 1. <= t <= 11.5]
        assert samples[-1][0] > 11.
        err = np.array([np.linalg.norm(p - c - 3. * self.normal) for t, p, c in samples])
        distance = [np.linalg.norm((p - c)[:2]) for t, p, c in samples]
        print('移动红点 真值水平距离 %.3f–%.3fm 相对位置误差 中位 %.3fm 最大 %.3fm 末段 %.3fm' %
              (min(distance), max(distance), np.median(err), max(err), err[-1]))
        assert max(abs(np.array(distance) - 3.)) < .20 and max(err) < .36 and err[-1] < .10
