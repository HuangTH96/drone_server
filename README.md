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
├── hub/                              地面控制 Hub（Python 3.9+，FastAPI）
│   ├── contract.py        829 行     协议合同：编解码 + wire/schema/semantics 三层校验
│   ├── control.py         432 行     授权、租约、请求生命周期、快照（不碰 socket、不 import asyncio）
│   ├── models.py           96 行     PendingRequest、DroneRecord 数据结构
│   ├── registry.py         59 行     飞机注册表：hello 登记、重启/身份冲突判定、3 s 离线
│   ├── runtime.py         129 行     asyncio UDP 适配：收发数据报，心跳 1 s、重传检查 25 ms
│   ├── web.py             148 行     FastAPI + WebSocket 适配：/ws/v1、/api/v1/*、100 ms 快照广播
│   ├── web_main.py         19 行     完整入口（Web + UDP），读环境变量
│   ├── __main__.py         43 行     无头入口（只开 UDP，协议测试用）
│   └── static/                       浏览器控制台：index.html、app.js(582)、control.css、overrides.css
│
├── sim_uav/                          参考模拟无人机（纯标准库，Python 3.8+）
│   ├── sim_uav/
│   │   ├── contract.py               与 hub/contract.py 逐字节相同
│   │   ├── agent.py       655 行     消息驱动状态机（报文进、报文出）
│   │   ├── authority.py              窗口 / 租约 / 去重
│   │   ├── tasks.py                  goto 任务机
│   │   ├── physics.py                点质量物理（一阶速度响应 τ=0.25 s）
│   │   ├── state.py                  state 报文构造（六组 + age_ms + 省略过期组）
│   │   ├── config.py                 JSON 配置与范围校验
│   │   └── runtime.py                UDP 收发 + 丢包/延迟注入（可 --seed 复现）
│   ├── tools/conformance.py  994 行  黑盒验收：假 Hub，12 个场景，不 import agent 内部
│   ├── tests/                        单测 + 弱网 + 12 场景 E2E
│   └── config.example.json
│
├── docs/
│   ├── UDP Control Protocol v2.0.md  权威合同正文（文件名保留 v2.0，内容是 v2.1）
│   ├── protocol/
│   │   ├── V2 协议图解.html          单文件交互式手册
│   │   └── v2/
│   │       ├── message.schema.json   报文结构（手工维护）
│   │       ├── fixtures.json         249 条向量（110 合法 / 139 非法），生成物，不要手改
│   │       ├── make_fixtures.py      向量生成器
│   │       ├── validate.py           离线三层校验器 + 覆盖率闸门
│   │       └── behavior.md           64 条时序规则，编号 B101–B804
│   ├── ARCHITECTURE.md / AGENT_INTEGRATION.md / COMPATIBILITY.md
│   └── LAN_DEPLOYMENT.md / PUBLIC_EDGE.md
│
├── tests/                            Hub 侧测试
├── tools/lan_smoke.py                操作者侧冒烟：用网页同款 WebSocket 驱动在线 Hub
├── scripts/run_hub.sh                启动脚本（检查 venv 与 Python ≥3.9 后启 uvicorn）
├── deploy/hub.service                systemd 单元
└── requirements.txt                  fastapi / uvicorn / websockets（jsonschema 仅离线工具用）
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
