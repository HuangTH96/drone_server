# 兼容矩阵

判据：L1 = 249 条向量全过；L2 = `conformance.py` 12 个场景全过。缺一不算对齐。

## 核心动作

| 实现 | 机型 / 固件 | arm | takeoff | land | velocity | goto | event | L1 | L2 | 备注 |
|---|---|---|---|---|---|---|---|---|---|---|
| `sim_uav` | SimUAV sim-2.1.0 | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | 12/12 | 参考实现（v2.1） |
| `drone_ws` (`master`) | ROS 1 Noetic + PX4 v1.14.3 SITL (`iris`) | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | 12/12 | `--profile real`；`wgs84`/`enu` 均支持（tag `v2.1-ros1`） |
| `drone_ws` (`ros2-humble`) | ROS 2 Humble + PX4 v1.14 (`iris` / 实机) | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | 12/12 | `--profile real`；`wgs84`/`enu` 均支持，含 VINS/YOPO 栈（tag `v2.1-ros2`） |
| `drone_server` (Hub) | — | — | — | — | — | — | — | — | — | Hub 侧，用 `test_closed_loop.py` 与 sim 闭环验证 |
| 待填 | | | | | | | | | | |

## v2.1 可选能力

不声明也用得上（回退到 v2.0 行为），声明了才生效。真机建议前三项全开。

| 实现 | `timeout_ms`（takeoff/land） | `facts.flight_phase` | `goto.relative_altitude_m` | `x-` 动作/事件/上报组 |
|---|---|---|---|---|
| `sim_uav` | 可配置（示例 30000） | ✅ 四态 | ✅ 0.5–120 m | ✅ 动作/事件/状态组均验证 |
| `drone_ws` (ROS 1 + PX4 SITL) | ✅ 30000 / 30000 | ✅ 四态 | ✅ 0.5–30.0 m | ✅ 未声明 `x-` 动作拒收 `UNSUPPORTED_ACTION` |
| `drone_ws` (ROS 2 Humble + PX4) | ✅ 30000 / 30000 | ✅ 四态 | ✅ 0.5–30.0 m | ✅ 未声明 `x-` 动作拒收 `UNSUPPORTED_ACTION` |
| `drone_server` (Hub) | ✅ 按声明等待 | ✅ 透传并优先显示 | ✅ 发出前门禁 | ✅ 已声明即放行 |
| 待填 | | | | |

## 怎么加一行

```bash
# 模拟机 / 局域网
python3 sim_uav/tools/conformance.py --agent <IP>:8090 --drone-id <id>

# 真机（放宽刹停与超时等待，判据不变）
python3 sim_uav/tools/conformance.py --agent <IP>:8090 --drone-id <id> --profile real
```

把型号、固件版本、支持的 frame（`wgs84` / `enu`）、L2 通过数填进来。不支持的列写 ✗ 并注明原因（例如没有 GPS 所以不声明 `goto`）。

### 已知记录

| 日期 | 实现 | 结果 | 备注 |
|---|---|---|---|
| 2026-12 | `sim_uav` sim-2.1.0 | L1 249/249、L2 12/12 | 正常链路与 20% 丢包 + 80 ms 延迟链路各跑一遍 |
| 2026-12 | `drone_ws` ROS 1 + PX4 v1.14.3 SITL | L1 249/249、L2 12/12 | `conformance.py --profile real`，实飞观测四态 `flight_phase` 全覆盖（`4e1b221` / `v2.1-ros1`） |
| 2026-12 | `drone_ws` ROS 2 Humble + PX4 | L1 249/249、L2 12/12 | `origin/ros2-humble`（`85ff400` / `v2.1-ros2`），`contract.py` 字节级一致 |
