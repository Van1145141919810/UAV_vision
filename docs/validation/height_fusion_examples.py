"""激光定高设计的离线算例。只计算高度修正建议，不接入飞行任务。

输入假定已完成时间对齐、安装和倾角补偿。固定基准 b0 取零，
因此 x 表示 (局部 Z - 离地净空) 相对基准的变化量，单位 m。
"""
import math
from collections import deque
from statistics import median


class Example:
    def __init__(self, grass=True):
        self.samples = deque(maxlen=5 if grass else 3)
        self.tau = 0.35 if grass else 0.20
        self.deadband = 0.03 if grass else 0.015
        self.smooth = self.offset = 0.0
        self.last = self.last_seen = None
        self.recent = deque()
        self.fast_since = None
        self.state = "collect"

    def step(self, t, x):
        if self.state == "pause" or (self.last_seen is not None and t <= self.last_seen):
            return self.offset
        gap = self.last_seen is not None and t - self.last_seen > 0.1
        self.last_seen = t
        if self.last is not None and t - self.last > 0.5:
            self.state = "pause"
            return self.offset
        if gap or x is None or not math.isfinite(x):
            self.samples.clear()
            self.recent.clear()
            self.fast_since = None
            self.state = "freeze"
        if x is None or not math.isfinite(x):
            return self.offset
        self.samples.append(x)
        if len(self.samples) < self.samples.maxlen:
            return self.offset
        m = median(self.samples)
        if abs(m - self.smooth) > 0.15:
            self.fast_since = None
            self.state = "freeze"
            return self.offset
        self.recent.append((t, m))
        while t - self.recent[0][0] > 0.500001:
            self.recent.popleft()
        if abs(m - self.recent[0][1]) > 0.10:
            if self.fast_since is None:
                self.fast_since = t
            elif t - self.fast_since >= 0.10:
                self.state = "pause"
                return self.offset
        else:
            self.fast_since = None
        dt = 1 / 30 if self.last is None else min(0.05, t - self.last)
        self.last = t
        self.smooth += (1 - math.exp(-dt / self.tau)) * (m - self.smooth)
        if abs(self.smooth) >= 0.20:
            self.state = "pause"
            return self.offset
        e = self.smooth - self.offset
        delta = math.copysign(max(0.0, abs(e) - self.deadband), e)
        self.offset += max(-0.10 * dt, min(0.10 * dt, delta))
        self.state = "track"
        return self.offset


def run(name, signal, expected):
    f = Example()
    history = []
    for i in range(300):
        t = i / 30.0
        value = f.step(t, signal(i, max(0, t - 2)))
        history.append(value)
        if f.state == "pause":
            break
    assert f.state == expected
    assert max(abs(a - b) for a, b in zip(history, history[1:])) <= 0.00500001
    print(f"{name}  {f.state}  t={t - 2:.2f}s  "
          f"peak={max(map(abs, history)):.4f}m  final={value:+.4f}m")
    return value


if __name__ == "__main__":
    assert run("草尖脉冲", lambda i, s: 0.18 if i in (90, 91) else 0, "track") == 0
    assert run("草面波动", lambda i, s: 0.04 * math.sin(4 * math.pi * s), "track") == 0
    assert run("缓慢上漂", lambda i, s: -min(0.12, 0.03 * s), "track") < 0
    assert run("缓慢下漂", lambda i, s: min(0.12, 0.03 * s), "track") > 0
    assert run("快速上漂", lambda i, s: -min(0.50, 0.25 * s), "pause") < 0
    assert run("持续遮挡", lambda i, s: 1.40 if i >= 60 else 0, "pause") == 0
    assert run("测距断流", lambda i, s: None if i >= 60 else 0, "pause") == 0
    assert run("短暂断流", lambda i, s: None if 60 <= i < 66 else 0, "track") == 0
