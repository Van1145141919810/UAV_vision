# TFmini Plus 机载接入

测距节点复用台架的 UART 解析器，通过 ROS 话题提供数据。项目的一键启动在提供 `--tfmini-config` 时拉起独立的 `tfmini_plus` 窗口。默认示例使用 `observe` 模式。

## 配置和启动

机载机使用 ROS Noetic、`sensor_msgs`、`diagnostic_msgs` 和 Python 3 的 `pyserial`。将 TFmini Plus 配置为 UART 标准厘米帧，建议用一次已知距离的台架测量确认单位。复制 [示例配置](../config/tfmini_plus.example.json)，填写实际的 `serial_device`，Linux 上优先使用 `/dev/serial/by-id/` 下的稳定设备路径。`baud` 要与模块一致。配置文件在启动时读取，修改后重启节点生效。

```bash
cp config/tfmini_plus.example.json ~/tfmini_plus.json
# 填写 serial_device 后检查配置
python3 tfmini_plus_node.py --config ~/tfmini_plus.json --check-config

# 使用已有 ROS 环境单独启动；或把选项传给 scripts/start_all.sh
bash scripts/start_tfmini_plus.sh --tfmini-config ~/tfmini_plus.json

# 查询本地距离与诊断
rostopic hz /vb09/tfmini_plus/range
rostopic echo -n 1 /vb09/tfmini_plus/range
rostopic echo /diagnostics
```

| 配置项 | 含义 |
| --- | --- |
| `mode` | `observe` 发布本地测距和诊断，`forward` 另外发布到 `mavros_topic`。 |
| `serial_device`, `baud` | 串口设备与波特率。节点以非阻塞 8N1 接收。 |
| `min_distance_cm`, `max_distance_cm`, `min_strength` | 有效距离窗口和置信门限。默认按设备规格，可按实测条件收紧。 |
| `poll_hz`, `publish_hz`, `diagnostics_hz` | 串口轮询、测距输出上限、诊断输出频率。 |
| `max_sample_age_s`, `reconnect_interval_s` | 主机收样后的最大有效期和串口故障后再次连接的间隔，单位为秒。 |
| `range_topic`, `diagnostics_topic`, `mavros_topic` | 本地测距、诊断与转发目的话题。 |
| `frame_id`, `field_of_view_rad` | `Range` 消息的传感器坐标系和光束视场，视场单位为弧度。 |

## 主程序订阅

- `/vb09/tfmini_plus/range` 的类型为 `sensor_msgs/Range`，`range` 是沿光束测到的斜距，单位为米。`header.stamp` 是节点收帧时的 ROS 时间。任务代码可以订阅该话题用于监控和记录，按自身需求检查时间戳和持续断流。
- `/diagnostics` 的类型为 `diagnostic_msgs/DiagnosticArray`，状态项名称为节点的 ROS 名称。记录最新通过校验帧的原始距离、强度、芯片温度、样本年龄和累计收帧统计。无设备或串口故障时提供错误信息。
- 节点每次发布取最新有效帧，按单调时钟丢弃过期数据。串口故障或有效期内出现过量积压后清空数据，从新帧恢复。校验失败计数，最近的完整测距帧若为弱信号、过曝或超出有效范围，会撤销待发样本。

## 近端盲区和低净空装机

手册把 0~10 cm 列为探测盲区：该区间没有固定错误码，表现为三类行为。

- 光强过曝时固件直接把距离置 0（`strength` 会停在饱和值 65535）。
- 更常见的是固定的非线性偏差：10 cm 以内发射光斑与接收视场无法完全重合，读数往往比实际距离偏大，并在该错误值附近小幅抖动。
- 目标极近且未饱和时，相位差计算可能错乱，偶尔跳到 0~1200 cm 内的异常值。

因此 `min_distance_cm` 默认按规格取 10 cm。机腹离地只有 2~5 cm 的小机型取不到 10 cm 以上的静置距离，需要同时做三件事：

1. 把节点的 `min_distance_cm` 降到实际静置距离。下层硬限是 `ABSOLUTE_MIN_DISTANCE_CM = 2 cm`；落在这条规格下限之下的窗口由 `TFminiPlusLimits.below_spec` 标出来。
2. 在 `~ground_clearance` 里显式设 `allow_below_spec: true`，确认接受“精度不保证”。不设时 `start_ground_clearance` 直接报错，避免盲区数据被静默当成可靠值使用。
3. 把 `agl_baseline_margin_m` 按现场调小（默认 0.03 m，贴边装可设 0）。这个余量原本硬编码为 3 cm：静置距离贴着规格下限（≈10 cm）时 `baseline < lo + 0.03` 永远成立，preflight 会拒绝起飞。

盲区装机的验收比常规装机更严：静置读数要稳定（不能出现 0 或大跳变）、举升过程要单调、起飞后用尺子实测的离地高度核对目标值。标定窗口的边界比较带 1 mm 容差，避免 `float32` 表示的 `0.02`、`0.10` 这类边界值被判成越界（`Range.range` 是 float32，2 cm 存成 0.019999999552965164）。

## MAVROS 转发台架验收

先在 `observe` 下核对已知距离、断流和拔插恢复。启用 `forward` 前，确认实际 ROS1 MAVROS 启用了 `distance_sensor` 插件，并在该实例的插件配置中加入对应订阅项。以下 `id` 为示例，应选同机未使用的编号，`PITCH_270` 对应正下视。 [MAVROS ROS1 配置示例](https://github.com/mavlink/mavros/blob/1.20.0/mavros/launch/px4_config.yaml#L126-L158)

```yaml
distance_sensor:
  tfmini_plus_sub:
    subscriber: true
    id: 30
    orientation: PITCH_270
```

确认 `mavros_topic` 与订阅项对应。飞控未解锁时先导出参数并核对当前高度源、测距辅助与已有测距实例。PX4 v1.12.3 上游的 `EKF2_RNG_AID` 默认值为 `1`，测试纯转发链路时要明确当前配置。通过飞控的 `listener distance_sensor` 检查方向、距离、更新与中断。读取到 MAVLink 测距只完成了传输验证，高度融合另做对照测试。 [PX4 v1.12.3 Range Aid 参数](https://github.com/PX4/PX4-Autopilot/blob/v1.12.3/src/modules/ekf2/ekf2_params.c#L997-L1015)

## 离线回归

```bash
python3 tools/tfmini_plus_test.py -v
```

离线测试覆盖帧解析、校验错误后重同步、有效性门限、过期与缓存清理、打开失败重试、断线重连、配置校验以及观测和转发模式。
