# `drone_server` — 无人机地面控制中心 & `sim_uav` 参考仿真（Protocol v2.1）

局域网地面控制 Hub（`hub/` + Web 控制台）与纯 Python 零依赖参考模拟无人机（`sim_uav/`）同仓管理，共同实现并验证 **UDP Control Protocol v2.1**（wire `version = 2`）。

> 第一次接触协议？直接用浏览器打开可视化手册：[V2 协议图解.html](<docs/protocol/V2 协议图解.html>)（含 `sim_uav` 完整报文 Trace、ROS 1 + PX4 SITL 链路对照与 `flight_phase` 互动演示）。

---

## 快速开始

### 1. 启动 Hub 与 Web 控制台

```bash
./scripts/run_hub.sh          # Web 控制台 http://127.0.0.1:8080 · UDP :8081
```

### 2. 启动内置模拟无人机 `sim_uav`

```bash
# 另开终端，连接本机 Hub
PYTHONPATH=sim_uav python3 -m sim_uav --hub-host 127.0.0.1 --hub-port 8081
# 或携带 v2.1 示例配置（takeoff/land 30s 超时 + goto 高度包络）
PYTHONPATH=sim_uav python3 -m sim_uav --config sim_uav/config.example.json
```

### 3. 一致性黑盒验收（可验 `sim_uav`，也可验 ROS 1 PX4 等第三方机载端）

```bash
# 校验离线 249 条向量（L1）
python3 docs/protocol/v2/validate.py

# 验收机载端 / PX4 SITL（L2，12 个黑盒场景）
python3 sim_uav/tools/conformance.py --agent <AGENT_IP>:8090 --drone-id px4-drone-01 --profile real
```

---

## 目录结构

```text
drone_server/
├── hub/                      # 地面控制 Hub（control.py, contract.py, runtime.py, web.py, static/）
├── sim_uav/                  # 参考模拟无人机（零外部依赖，stdlib-only，含 tools/conformance.py）
├── docs/
│   ├── README.md             # 文档索引
│   ├── UDP Control Protocol v2.0.md   # v2.1 权威协议规范
│   ├── AGENT_INTEGRATION.md  # 机载端接入指南（含 PX4 / ROS 1 适配清单）
│   ├── COMPATIBILITY.md      # 兼容矩阵（Hub / sim_uav / ROS 1 + PX4 SITL）
│   └── protocol/
│       ├── V2 协议图解.html   # 单文件交互式协议手册（推荐首读）
│       └── v2/               # message.schema.json, fixtures.json (249), validate.py, behavior.md (64 条)
├── tests/                    # Hub 测试（含契约哈希门禁与 sim_uav UDP 真实闭环）
├── tools/lan_smoke.py        # 局域网端到端冒烟脚本
└── scripts/run_hub.sh        # Hub 一键启动脚本
```

---

## 三端测试与门禁

```bash
# 1. 协议 249 条 L1 向量
python3 docs/protocol/v2/validate.py

# 2. Hub 单元测试（含 contract.py 哈希校验、Web API 与真实 UDP 闭环）
pytest -v tests

# 3. 内置 sim_uav 全套测试（含 249 向量校验、弱网测试与 12 场景 conformance E2E）
cd sim_uav && python3 -m unittest discover -s tests -t .
```

外部配套机载端维护在独立仓库 [drone_ws](https://github.com/the-ninth-moon/drone_ws) 的两个分支，均与本仓共享完全相同的 `contract.py`（SHA-256 字节级一致）并完成 v2.1 升级验证：
- **`master`（tag `v2.1-ros1`）**：Jetson Orin NX · ROS 1 Noetic · PX4 v1.14.3 SITL / 实机；
- **`ros2-humble`（tag `v2.1-ros2`）**：ROS 2 Humble · PX4（含 VINS-Fusion / YOPO 自主飞行栈）。
