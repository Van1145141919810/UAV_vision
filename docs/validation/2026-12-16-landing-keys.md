# 正常降落 J 与紧急降落 L

2026-12-16，基线 `e6618a0` 加本地修改。Linux、Python 3.11、ROS 桩、伪终端和模拟飞行器。未连接飞机，未改 PX4 参数。关联 [#18](https://github.com/forlwow/UAV_vision/issues/18)。[项目记忆](../PROJECT_MEMORY.md) · [接口说明](../INTERFACE.md#降落按键和状态)

## 为什么分键

操作员习惯在紧急情况下连续按 L。旧单键方案中，同一次轮询内的五个 L 会合并成一个标志，跨阶段到达的相同字符则可能提前交接。终端没有物理松键事件。新方案让每个键只表达一种意图，不需要根据间隔推测操作员想做什么。

- 正常手动段按 J，清除移动前馈，按本次档案正常下降。巡逻已暂停、停靠或影子任务结束后均可用。保护阻塞、任务执行或已在下降时不接受新的 J 请求。
- L 请求 PX4 AUTO.LAND。单独锁存直接交接意图，保留已有 LAND 首因。局部 Z 和激光辅助下降都可被 L 中断。任务阶段切换时保留已到达的 L、X，丢弃旧的移动和授权按键。
- 冲刺和制动仍按原规则推迟 LAND。一次 `dash_l` 模拟中，从收到 L 到请求 AUTO.LAND 为 4.26 秒。此值取决于轨迹和按键时机。L 不具备临撞避障或保证刹停的能力。
- X 优先于 L，L 优先于 J。飞手已接管时不再请求切换飞行模式。程序收到请求、飞控确认模式、实际触地上锁分别核对。

## 离线复现

在仓库根目录运行。仿真使用临时档案和独立的模拟终端，保留 Python 断言。

```bash
python3 tools/height_protection_test.py
node --test tools/monitor_status_test.js
python3 tools/reddot_mission_test.py --strict
for scene in dock_height_j shadow_height_j dock_height_jj dock_height_jl \
  dock_height_l shadow_height_l dock_height_ll dock_height_mixed \
  dock_local_j dock_local_l dock_local_jl takeoff_l dash_l \
  dock_height dock_height_local dock_height_blind dock_height_local_estimate_loss dock_height_land_refused
do
  python3 sim/run_sim.py "$scene" </dev/null || break
done
```

| 覆盖 | 结果 |
| --- | --- |
| 高度保护与降落 76 项，网页状态 16 项 | 通过。含跨阶段积压、连发、混合按键、断连、飞手接管和未确认 |
| 激光档案停靠 J、影子 J、停靠连续 J | 首次 `land_handoff` 的合成净空均约 0.408 m，交接设置 0.40 m，原因为 `near_ground` |
| 激光档案 J 后 L | 已下发负垂直速度，随后因 `laser_descend L 键` 提前交接 |
| 激光档案直接 L、跨阶段重复 L、J/L 混合 | 跳过任务侧下降，仅一次 AUTO.LAND 请求 |
| 局部 Z 档案 J、L、J 后 L | 分别执行局部下降、跳过下降、中断下降 |
| 起飞 L 和冲刺 L | 分别停止爬升、延后至冲刺和制动结束交接 |
| 其余 5 项高度仿真 | 原起降、近地盲区、估计失效和飞控拒绝切模式符合预期。拒绝时仅一次请求，记录 `unconfirmed` |
| 红点严格回归 | 快速 14 项及闭环 5 项通过。停靠后用 J，抵近丢失后回手动用 L，另含两次穿环 |

本地快速检查通过，包括 Python 3.8 语法、模式隔离、接线、预检和网页回归。Chromium 打开红点模拟网页的 6 个标签页，控制台无错误或警告。

13 个按键闭环均检查一次 AUTO.LAND 请求、遥测确认、无空中强制停桨和最终解除武装。仿真无法证明实机的模式切换延迟、高度变化、横向制动距离或新遥控器接管能力。实机验证需对齐 `events.log`、`height_control.jsonl` 和 PX4 ULog，分别确认请求、模式、净空和落地状态。
