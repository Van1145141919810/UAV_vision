"""用伪终端复现冲刺重复确认。仅运行至 Commit 返回，不连接飞控。

python3 docs/validation/commit_key_repeat.py
返回 1 表示仍存在误放行或对照组不符合预期。独立诊断，不计入常规 CI。
"""
import os
import select
import sys
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import reddot_mission_test as test  # 优先加载 sim/stubs
from vb09.flight.devices import KeyReader
from vb09.flight.mission import MissionCtx


def replay(keys, *, slow=False, lost=(), moving_until=0, replan=None):
    with ExitStack() as stack:
        case = test.Launch()
        stack.callback(case.doCleanups)
        case.setUp()
        ctx = case.ctx
        case.clock.dt = 1.0 / test.C.GATE_LOOP_HZ
        ctx.plan.need_confirm = slow
        if slow:
            ctx.plan.v -= .2
        master, slave = os.openpty()
        stack.callback(os.close, master)
        stack.callback(os.close, slave)
        with patch("sys.stdin", SimpleNamespace(fileno=lambda: slave)):
            ctx.keys = stack.enter_context(KeyReader())
        tick_id = 0

        def inject(i):
            if i in keys:
                os.write(master, keys[i].encode("ascii"))
                if not select.select([slave], [], [], 1.):
                    raise RuntimeError("伪终端未收到按键")

        def tick():
            nonlocal tick_id
            tick_id += 1
            dt = case.clock.step()
            inject(tick_id)
            MissionCtx._poll_operator(ctx, dash=False)
            case.send(published=tick_id not in lost, target=(3., .08 if replan else 0., 1.5))
            return dt

        def make_plan(context, *_):
            context.plan = SimpleNamespace(**vars(context.plan))
            context.plan.need_confirm = replan == "slow"
            if context.plan.need_confirm and not slow:
                context.plan.v -= .2
            return context.plan

        ctx.tick = tick
        ctx.vel = lambda: (.3 if tick_id < moving_until else 0., 0., 0.)
        plan = stack.enter_context(patch("vb09.flight.steps.track.make_plan", side_effect=make_plan))
        stack.enter_context(patch("vb09.flight.steps.track.turn_to"))
        inject(0)  # 进入 Commit 之前已经到达终端缓冲区的输入
        try:
            case.step.run(ctx, ctx.locked)
        except test.StepFail:
            # 排除其他原因导致的提前退出。
            if not ctx.fail.called or "未通过" not in ctx.fail.call_args.args[0]:
                raise
            result = None
        else:
            result = tick_id
        if plan.call_count != int(bool(replan)):
            raise AssertionError("重规划次数不符")
        return result


def main():
    cases = [
        ("首次 G", {1: "g"}, {}, 1),
        ("首次降速 Y", {1: "y"}, dict(slow=True), 1),
        ("否决后无输入", {1: "g"}, dict(lost={1}), None),
        ("否决后每拍 G", dict.fromkeys(range(1, 60), "g"), dict(lost={1}), None),
        ("否决后隔一拍 G", {1: "g", 3: "g"}, dict(lost={1}), None),
        ("否决后隔一拍 Y", {1: "y", 3: "y"}, dict(lost={1}, slow=True), None),
        ("否决后 500ms 再收到 G", {1: "g", 16: "g"}, dict(lost={1}), None),
        ("等稳时丢失后重复 G", {1: "g", 16: "g"}, dict(lost={5}, moving_until=12), None),
        ("同速重规划后重复 G", {1: "g", 3: "g"}, dict(replan="same"), None),
        ("降速重规划后重复 Y", {1: "y", 3: "y"}, dict(slow=True, replan="slow"), None),
        ("G 改 Y 后仍重复 G", {1: "g", 3: "g"}, dict(replan="slow"), None),
        ("提示前积压 G", {0: "g"}, {}, None),
        ("提示前积压 Y", {0: "y"}, dict(slow=True), None),
    ]
    failures = 0
    for name, keys, options, expected in cases:
        result = replay(keys, **options)
        failures += int(result != expected)
        outcome = "超时未放行" if result is None else "第 %d 拍放行" % result
        print("PASS" if result == expected else "FAIL", name, outcome)
    print("与预期不符 %d/%d" % (failures, len(cases)))
    return int(bool(failures))


if __name__ == "__main__":
    sys.exit(main())
