"""Reference vehicle agent for UDP Control Protocol v2.1.

The agent is a pure message-driven state machine: the runtime hands it whole
datagrams and a monotonic clock, it hands back whole datagrams. That keeps it
testable without sockets and keeps the protocol logic independent of asyncio.

Everything temporal is here or in :mod:`authority`/:mod:`tasks`; the rules are
cited by their ``B`` number so a failing conformance scenario points straight at
the paragraph it violates.
"""

# =============================================================================
# sim_uav/agent.py  参考实现：模拟无人机上的 vehicle agent（带中文注释版）
# 
# Hub 和 agent 双向通信
# Hub → agent：heartbeat / authority / command / velocity
# agent → Hub：hello / window / state / ack / result / event / error / bye
#
# 设计要点：
#   1. 纯状态机：报文进（handle_datagram）、报文出（take_outbox）、时间由外部传入（now）
#   2. 外部循环（runtime.py）负责：收到 UDP → handle_datagram；周期调用 tick；把 take_outbox() 取出的数据报 sendto 给 Hub。
#   3. 协议安全三件套在 authority.py：WindowBook（窗口）/ LeaseBook（租约）/ DedupCache（去重）。
#   4. 飞机本体是 VehiclePhysics（点质量模型）。
# =============================================================================

from __future__ import annotations

import logging
from dataclasses import dataclass

from . import contract
from .authority import DedupCache, LeaseBook, WindowBook
from .physics import VehiclePhysics
from .state import StateBuilder
from .tasks import GotoTask

LOGGER = logging.getLogger("sim_uav.agent")

HEARTBEAT_SILENCE_BEFORE_REHELLO_S = 3.0            # 超过 3 s 没收到 Hub 心跳 → 视为握手失效，重新发 hello（Hub 可能重启或已判本机离线）
ERROR_REPEAT_INTERVAL_S = 5.0                       # 同一种 error code 至少间隔 5 s 才再发一次，防止坏报文刷屏
RESERVED_ACTIONS = ("abort", "land")                # 这些紧急动作占用去重缓存的保留额度（B403），不会被普通命令挤出缓存


# 待完成的离散命令（takeoff / land）：机体动作需要时间，result 要等到真的完成或超时才回
@dataclass
class Pending:
    """A discrete command whose result waits for the airframe (B405/B406)."""

    key: tuple
    request_id: str
    kind: str                           # 命令类别："takeoff" 或 "land"
    deadline: float                     # 最晚完成时刻（agent 单调时钟）；超时就回 failed，不能沉默（B406）
    target_altitude_m: float = 0.0      # takeoff 的目标高度，用来判断是否到达
    timeout_s: float = 0.0              # 该动作声明的超时（秒），只用于生成报错文字

class SimAgent:
    """ 仿真代理

    对外仅开放接口：
        1. start()              记录启动时刻并发出第一条 hello
        2. tick()               周期调用：推进物理、看门狗、任务，发出到期报文
        3. handle_datagram()    每收到一个 UDP 数据报调用一次
        4. take_outbox          取走并清空待发数据报，由外部循环负责 sendto
        5. shutdown             正常退出：发 bye，Hub 立即判离线
    
    其余为内部处理

    Attributes:
        config                  配置文件
        session_id              本次运行的会话 id（uuid4），每次启动重新生成；Hub 靠它区分"同一会话"和"重启"（B103）
        sequence                报文序号，每发一条加 1，到上限后回绕
        physics                 飞机本体（VehiclePhysics）：位置、速度、模式、电量、解锁/在空等；
        windows                 接收窗口簿（WindowBook）：每个 window_period 发一个新窗口，在有效期内可被任意多条报文引用，用来防重放
        lease                   控制租约簿（LeaseBook）：独占、只能由带当前 lease_id 的心跳续期，租约到期则归零并悬停
        dedup                   请求去重缓存（DedupCache），键为 (Hub 会话 id, 请求 id)，同内容重发只回放旧回复，不重复执行
        state                   状态构造器（StateBuilder）：把 physics 的当前量组装成 state 报文的各个分组（facts/pose/battery/gps/home/task）
        task                    当前运行中的 goto 任务（GotoTask），没有任务为 None；同一时刻至多一个
        pending                 等待机体完成的离散命令（takeoff / land），键与 dedup 相同；完成或超时后才回 result
    """

    def __init__(self, config) -> None:
        self.config = config
        self.session_id = contract.new_session_id()
        self.sequence = 0

        # 假飞机本体（位置、速度、模式、电量）
        self.physics = VehiclePhysics(
            limits=config.limits,
            home=config.home,
            battery_capacity_mah=config.battery_capacity_mah,
            battery_initial_percent=config.battery_initial_percent,
            failsafe=bool(config.failsafe),
        )
        
        self.windows = WindowBook(config.window_period_s, config.window_valid_s)
        self.lease = LeaseBook(config.timing["lease_ttl_ms"] / 1000.0)
        self.dedup = DedupCache()
        
        # 把 physics 的当前量组装成 state 报文的各个分组（facts/pose/battery/gps/home/task）
        self.state = StateBuilder(
            self.physics,
            config.home,
            gps_hz=config.rates["gps_hz"],
            battery_hz=config.rates["battery_hz"],
            report_link=config.report_link,
            impairment=config.impairment,
        )

        self.task: GotoTask | None = None
        self.pending: dict[tuple, Pending] = {}

        self._outbox: list[bytes] = []                  # 待发送的数据报；由外部通过 take_outbox() 取走并真正发出
        self._task_key: tuple | None = None             # 当前任务对应的请求键，任务结束时用它给原请求回 result
        self._hello_confirmed = False                   # 是否已收到过 Hub 的心跳（握手完成）
        self._last_heartbeat = -1e9                     # 最近一次心跳到达的时刻
        self._next_hello = 0.0                          # 下一次允许发 hello 的时刻
        self._next_state = 0.0                          # 下一次发 state 的时刻
        self._lease_lost_reported = False               # 租约到期事件是否已经上报，避免重复上报
        self._started_at = -1e9                         # 启动时刻
        self._last_tick: float | None = None            # 上一次 tick 的时刻：用来算 dt，也充当 _now()
        self._error_marks: dict[str, float] = {}        # 每种 error code 上次发送的时刻（限频用）
        self._log_marks: dict[str, float] = {}          # 每种日志 key 上次打印的时刻（限频用）
        self._hub_window_seen: str | None = None        # 心跳里回带的窗口 id，仅作为回程链路畅通的证据
        self._event_counter = 0                         # event.id 的序号
        self._last_velocity_sample: float | None = None # 最近一次被接受的速度样本时刻，供速度看门狗使用（B802）

    # ------------------------------------------------------------------ life

    def start(self, now: float) -> None:
        """ 启动：记录起点并立刻发出第一条hello """
        self._started_at = now
        self._next_hello = now
        self._emit_hello(now)

    def shutdown(self, now: float) -> None:
        """ 正常退出 """
        self._emit("bye", {"reason": "shutdown"}, now)

    def take_outbox(self) -> list[bytes]:
        """ 取走并清空待发数据报
        
        外部循环负责真正 sendto 给 Hub
        """
        outbox, self._outbox = self._outbox, []
        return outbox

    def status_line(self) -> str:
        """ 给终端看的一行状态摘要 """
        physics = self.physics
        return ("%s mode=%s armed=%s air=%s alt=%.2f lease=%s task=%s"
                % (self.config.drone_id, physics.mode, physics.armed,
                   physics.in_air, physics.up,
                   "held" if self.lease.valid(self._now()) else "none",
                   self.task.request_id if self.task else "-"))

    # --------------------------------------------------------------- inbound

    def handle_datagram(self, raw: bytes, peer: tuple, now: float) -> None:
        """ 入口
        
        每收到一个UDP数据报调用一次。
        """
        ok, layer, reason, message = contract.classify(raw)
        if not ok:
            self._on_invalid(raw, layer, reason, now)
            return
        if message["type"] == "error":
            # B701: never answer an error with an error.
            LOGGER.info("hub reported %s: %s", message["data"]["code"],
                        message["data"]["message"])
            return
        if not self._peer_allowed(peer):
            self._log_throttled("peer", now,
                                "ignoring datagram from %s:%s (not the configured hub)",
                                peer[0], peer[1])
            return

        kind = message["type"]
        if kind == "heartbeat":
            self._on_heartbeat(message, now)
        elif kind == "authority":
            self._handle_request(message, now, authority=True)
        elif kind == "command":
            self._handle_request(message, now, authority=False)
        elif kind == "velocity":
            self._on_velocity(message, now)
        else:
            self._send_error("UNSUPPORTED_MESSAGE",
                             "hub must not send %s" % kind, None, now)

    def _on_invalid(self, raw: bytes, layer: str, reason: str, now: float) -> None:
        """ 处理校验失败的数据报 
        
        结构/语义失败 -> 返回 BAD_MESSAGE；版本号不对 -> 回 UNSUPPORTED_VERSION
        """
        if layer == "wire":
            # We cannot trust anything in the datagram, including its type.
            self._log_throttled("wire", now, "dropped undecodable datagram: %s", reason)
            return
        loose = _loose_json(raw)
        if isinstance(loose, dict) and loose.get("type") == "error":
            return
        if isinstance(loose, dict) and loose.get("version") not in (None, 2):
            self._send_error("UNSUPPORTED_VERSION",
                             "wire version %r is not accepted" % (loose.get("version"),),
                             None, now)
            return
        self._send_error("BAD_MESSAGE", reason, None, now)

    def _peer_allowed(self, peer: tuple) -> bool:
        """ 来源过滤
        
        只比较 IP ，不比较端口。配制成通配地址时一律放行
        """
        host = self.config.hub_addr
        if host in ("", "0.0.0.0", "::"):
            return True
        return peer[0] == host

    def _on_heartbeat(self, message: dict, now: float) -> None:
        """ 心跳处理
        
        1. 核对目标会话
        2. 标记握手完成
        3. 只有当心跳带的 lease_id 和当前持有的一致时才续租。心跳是租约唯一的续期手段（B302）
        """
        data = message["data"]
        if data["target_session_id"] != self.session_id:
            self._send_error("SESSION_MISMATCH",
                             "heartbeat is addressed to another session", None, now)
            return
        self._hello_confirmed = True
        self._last_heartbeat = now
        # B207: the window id in a heartbeat may already have rotated away; it is
        # only evidence that the return path works, never a lease condition.
        self._hub_window_seen = data["window_id"]
        lease_id = data["lease_id"]
        if lease_id is None:
            return
        if self.lease.lease_id is None or self.lease.lease_id != lease_id:
            self._log_throttled("lease-id", now,
                                "heartbeat carries unknown lease %s; not renewing", lease_id)
            return
        if not self.lease.renew(lease_id, now):
            self._log_throttled("lease-expired", now,
                                "heartbeat arrived after the lease expired; not renewing")

    def _on_velocity(self, message: dict, now: float) -> None:
        """ 速度样本处理
        
        样本没有id、没有result，检查 会话 -> 窗口 → 租约 → 速度通道是否已打开 → 各轴限幅，有任何一项检查不通过，就静默丢弃
        """
        data = message["data"]
        # 关卡 1/5：是不是发给本会话的
        if data["target_session_id"] != self.session_id:
            return

        # 关卡 2/5：窗口必须有效（B203）
        if not self.windows.is_valid(data["window_id"], now):
            return  # B203: samples with a stale window are dropped silently
        
        # 关卡 3/5：租约必须有效且 id 一致
        if not self.lease.valid(now) or data["lease_id"] != self.lease.lease_id:
            return  # B509: no result channel for samples
        
        # 关卡 4/5：速度通道必须已经用 velocity start 打开
        if not self.physics.control_active:
            self._log_throttled("control-inactive", now,
                                "velocity sample while the channel is closed")
            return
        
        # 关卡 5/5：逐轴检查上限；任一轴超限 → 整帧拒绝，绝不裁剪（B417）
        limits = self.config.limits
        checks = (
            ("forward_m_s", limits.max_forward_m_s),
            ("right_m_s", limits.max_right_m_s),
            ("up_m_s", limits.max_up_m_s),
            ("yaw_rate_deg_s", limits.max_yaw_rate_deg_s),
        )
        for field, limit in checks:
            if abs(data[field]) > limit + 1e-9:
                self._send_error("OUT_OF_RANGE",
                                 "%s exceeds %.2f" % (field, limit), None, now)
                return  # B417: reject the whole sample, never clamp
        
        # 全部通过：把机体系速度交给物理模型。真机里这一步是发布 /drone/cmd_vel
        self.physics.set_body_velocity(
            data["forward_m_s"], data["right_m_s"], data["up_m_s"],
            data["yaw_rate_deg_s"])
        self._last_velocity_sample = now

    # -------------------------------------------------------------- requests

    def _handle_request(self, message: dict, now: float, *, authority: bool) -> None:
        """ command 和 authority 的公共入口
        
        处理顺序： 会话核对 → ① 去重 → ② 窗口 → ③ 租约（仅 command）→ ④ 执行。
        """
        data = message["data"]
        request_id = data["id"]

        # 请求不是发给本会话的（Hub 拿着旧会话 id）→ SESSION_MISMATCH
        if data["target_session_id"] != self.session_id:
            self._send_error("SESSION_MISMATCH",
                             "request is addressed to another session",
                             request_id, now)
            return

        key = (message["session_id"], request_id)       # 去重键：Hub 会话 id + 请求 id
        fingerprint = self.dedup.fingerprint(data)      # 请求内容指纹：区分「同内容重发」和「同 id 不同内容」
        # ① 去重：这个请求以前见过吗？见过就不再执行，只回放缓存的回复
        entry = self.dedup.lookup(key, now)
        if entry is not None:
            if entry.fingerprint != fingerprint:
                self._emit_result(contract.result_data(
                    request_id, "rejected", "REQUEST_CONFLICT",
                    "same id, different payload"))
                return
            if entry.acked:
                self._emit("ack", {"id": request_id}, now)
            if entry.result is not None:
                self._emit("result", entry.result, now)
            return

        # 首次见到：登记进去重缓存。authority 以及 abort / land / velocity(stop) 占用保留额度（B403）
        action = None if authority else data["action"]
        reserved = authority or action in RESERVED_ACTIONS or (
            action == "velocity" and data["params"].get("op") == "stop")
        self.dedup.remember(key, fingerprint, now, reserved=reserved)

        # ② 窗口：必须引用本机发出且仍在有效期内的窗口；过期的请求不产生任何状态变化（B203）
        if not self.windows.is_valid(data["window_id"], now):
            self._reject(key, request_id, "WINDOW_EXPIRED", "receive window expired", now)
            return
        # ``authority`` is how a lease comes into existence, so it cannot
        # require one; only commands are gated on holding the lease.
        # ③ 租约：只有 command 需要持有租约；authority 本身就是产生租约的途径
        if not authority:
            if not self.lease.valid(now):
                self._reject(key, request_id, "LEASE_NOT_HELD", "no lease is held", now)
                return
            if data["lease_id"] != self.lease.lease_id:
                self._reject(key, request_id, "LEASE_INVALID", "stale lease id", now)
                return

        # ④ 全部关卡通过，分发执行
        if authority:
            self._do_authority(data, key, now)
        else:
            self._do_command(data, key, now)

    def _do_authority(self, data: dict, key: tuple, now: float) -> None:
        """ 租约授予 / 撤销
        
        由 Hub 发起，Hub 是唯一裁判，agent 不做仲裁
        """
        op = data["op"]
        if op == "grant":
            self.lease.grant(data["lease_id"], data["operator_id"],
                             data["lease_ttl_ms"] / 1000.0, now)
            self._lease_lost_reported = False
            self._emit_event("AUTHORITY_GRANTED", now,
                             detail={"operator_id": data["operator_id"]})
            self._accept(key, data["id"], now)
            self._finish(key, data["id"], "success", "ACCEPTED",
                         "control granted to %s" % data["operator_id"], now)
            return

        if self.lease.lease_id is not None and data["lease_id"] != self.lease.lease_id:
            self._reject(key, data["id"], "LEASE_INVALID",
                         "revoke must name the lease that is actually held", now)
            return
        self._cancel_task(now, "TASK_PREEMPTED", "control revoked")
        self.physics.hover()
        self.lease.revoked()
        self._emit_event("AUTHORITY_LOST", now, severity="warning")
        self._accept(key, data["id"], now)
        self._finish(key, data["id"], "success", "ACCEPTED",
                     "control revoked; hovering", now)

    def _do_command(self, data: dict, key: tuple, now: float) -> None:
        """ 命令分发
        
        声明门 → 预检 → 按动作执行。

        回复约定：被接受的请求先 ack，终态再 result；被拒绝的只有 result（B407）。
        """
        action, params, request_id = data["action"], data["params"], data["id"]

        if action not in self.config.capabilities():
            self._reject(key, request_id, "UNSUPPORTED_ACTION",
                         "%s is not declared in hello.capabilities" % action, now)
            return

        outcome = self._precheck(action, params, now)
        if outcome is not None:
            status, code, message = outcome
            if status == "already_satisfied":
                self._accept(key, request_id, now)
                self._finish(key, request_id, status, code, message, now)
            else:
                self._reject(key, request_id, code, message, now)
            return

        if action == "abort":
            had_task = self.task is not None
            had_control = self.physics.control_active
            self._cancel_task(now, "TASK_PREEMPTED", "aborted by operator")
            self.physics.hover()
            self._accept(key, request_id, now)
            if had_task or had_control:
                self._finish(key, request_id, "success", "ACCEPTED",
                             "aborted; hovering", now)
            else:
                self._finish(key, request_id, "already_satisfied",
                             "ALREADY_SATISFIED", "nothing to abort", now)
            return

        if action == "arm":
            self.physics.arm()
            self._emit_event("ARMED", now)
            self._accept(key, request_id, now)
            self._finish(key, request_id, "success", "ACCEPTED", "armed", now)
            return

        if action == "disarm":
            self.physics.disarm()
            self._emit_event("DISARMED", now)
            self._accept(key, request_id, now)
            self._finish(key, request_id, "success", "ACCEPTED", "disarmed", now)
            return

        if action == "takeoff":
            self._cancel_task(now, "TASK_PREEMPTED", "preempted by takeoff")
            altitude = float(params["relative_altitude_m"])
            self.physics.takeoff(altitude)
            self._emit_event("TAKEOFF_STARTED", now, detail={"relative_altitude_m": altitude})
            self._accept(key, request_id, now)
            timeout_s = self.config.action_timeout_s(action)
            self.pending[key] = Pending(key=key, request_id=request_id, kind="takeoff",
                                        deadline=now + timeout_s,
                                        target_altitude_m=altitude, timeout_s=timeout_s)
            return

        if action == "land":
            self._cancel_task(now, "TASK_PREEMPTED", "preempted by land")
            self.physics.land()
            self._emit_event("LANDING_STARTED", now)
            self._accept(key, request_id, now)
            timeout_s = self.config.action_timeout_s(action)
            self.pending[key] = Pending(key=key, request_id=request_id, kind="land",
                                        deadline=now + timeout_s, timeout_s=timeout_s)
            return

        if action == "velocity":
            if params["op"] == "start":
                self._cancel_task(now, "TASK_PREEMPTED", "preempted by velocity control")
                self.physics.start_velocity_control()
                self._last_velocity_sample = now
                self._accept(key, request_id, now)
                self._finish(key, request_id, "success", "ACCEPTED",
                             "velocity channel open", now)
            else:
                self.physics.stop_velocity_control()
                self._accept(key, request_id, now)
                self._finish(key, request_id, "success", "ACCEPTED",
                             "velocity channel closed", now)
            return

        if action == "goto":
            self._cancel_task(now, "TASK_PREEMPTED", "preempted by goto")
            task = GotoTask(request_id, params, self.config.home, self.config.limits,
                            now, int(now * 1000), timeout_s=self.config.task_timeout_s)
            task.begin(self.physics)
            self.task = task
            self._task_key = key
            self._emit_event("TASK_STARTED", now, task_id=request_id,
                             detail={"frame": task.frame})
            self._accept(key, request_id, now)
            return

        self._reject(key, request_id, "UNSUPPORTED_ACTION", "unhandled action", now)

    def _precheck(self, action: str, params: dict, now: float):
        """ 预检
        
        返回 None 表示通过；返回 (status, code, message) 表示提前结束这条命令。
        """
        physics = self.physics
        if action == "arm":
            if physics.armed:
                return ("already_satisfied", "ALREADY_SATISFIED", "already armed")
            if physics.in_air:
                return ("rejected", "ALREADY_AIRBORNE", "cannot arm in flight")
            if not physics.armable:
                return ("rejected", "NOT_ARMABLE", "vehicle is not armable")
            return None
        if action == "disarm":
            if not physics.armed:
                return ("already_satisfied", "ALREADY_SATISFIED", "already disarmed")
            if physics.in_air:
                return ("rejected", "NOT_LANDED", "cannot disarm in flight")
            return None
        
        # 要求： 已解锁、在地面、没在降落，且目标高度在声明范围内
        if action == "takeoff":
            if not physics.armed:
                return ("rejected", "NOT_ARMED", "arm before takeoff")
            if physics.in_air:
                return ("rejected", "ALREADY_AIRBORNE", "already airborne")
            if physics.mode == "AUTO_LAND":
                return ("rejected", "LANDING_IN_PROGRESS", "landing in progress")
            span = self.config.capabilities()["takeoff"]["relative_altitude_m"]
            altitude = float(params["relative_altitude_m"])
            if altitude < span["min"] - 1e-9 or altitude > span["max"] + 1e-9:
                return ("rejected", "OUT_OF_RANGE",
                        "altitude %.2f outside [%.2f, %.2f]"
                        % (altitude, span["min"], span["max"]))
            return None
        if action == "land":
            if not physics.in_air:
                return ("rejected", "NOT_AIRBORNE", "already on the ground")
            return None
        
        # 要求： 已解锁、在空中、无 failsafe、姿态稳定（readiness）；通道已开则 already_satisfied
        if action == "velocity":
            if params["op"] == "stop":
                if not physics.control_active:
                    return ("already_satisfied", "ALREADY_SATISFIED",
                            "velocity channel already closed")
                return None
            if physics.control_active:
                return ("already_satisfied", "ALREADY_SATISFIED",
                        "velocity channel already open")
            if not physics.armed:
                return ("rejected", "NOT_ARMED", "arm before velocity control")
            if not physics.in_air:
                return ("rejected", "NOT_AIRBORNE", "take off before velocity control")
            if physics.failsafe:
                return ("rejected", "CONTROL_NOT_READY", "failsafe is engaged")
            if not physics.readiness(now):
                return ("rejected", "CONTROL_NOT_READY", "vehicle is not stable yet")
            return None

        # 要求： 已解锁、在空中、坐标系(frame) 已声明、水平距离与目标高度都在声明范围内、且有可用定位
        if action == "goto":
            if not physics.armed:
                return ("rejected", "NOT_ARMED", "arm before goto")
            if not physics.in_air:
                return ("rejected", "NOT_AIRBORNE", "take off before goto")
            capability = self.config.capabilities().get("goto")
            frame = params["position"]["frame"]
            if capability is None or frame not in capability["frames"]:
                return ("rejected", "OUT_OF_RANGE", "frame %r is not supported" % frame)
            probe = GotoTask("probe", params, self.config.home, self.config.limits,
                             now, int(now * 1000))
            distance = physics.horizontal_distance_to(probe.goal_east, probe.goal_north)
            if distance > capability["max_distance_m"]:
                return ("rejected", "OUT_OF_RANGE",
                        "target is %.0f m away, limit is %.0f m"
                        % (distance, capability["max_distance_m"]))
            # v2.1: the altitude envelope is enforced here as well as in the Hub,
            # because a target can be reached by a peer that skipped the check.
            span = capability.get("relative_altitude_m")
            position = params["position"]
            target_altitude = (position.get("up_m") if frame == "enu"
                               else position.get("relative_altitude_m"))
            if span is not None and target_altitude is not None:
                if not (span["min"] - 1e-9 <= target_altitude <= span["max"] + 1e-9):
                    return ("rejected", "OUT_OF_RANGE",
                            "target altitude %.2f m outside [%.2f, %.2f]"
                            % (target_altitude, span["min"], span["max"]))
            if self.state._gps is None or self.state._gps["fix_type"] < 2:
                return ("rejected", "STATE_UNAVAILABLE", "no usable position fix")
            return None
        return None

    # --------------------------------------------------------------- replies

    def _accept(self, key: tuple, request_id: str, now: float) -> None:
        """ ack
        
        表示「我收到并接受执行」。只给被接受的请求发；被拒绝的请求没有 ack（B407）
        """
        entry = self.dedup.lookup(key, now)
        if entry is not None and not entry.acked:
            entry.acked = True
        self._emit("ack", {"id": request_id}, now)

    def _finish(self, key: tuple, request_id: str, status: str, code: str,
                message: str, now: float) -> None:
        data = contract.result_data(request_id, status, code, message)
        self.dedup.complete(key, data, now)
        self._emit("result", data, now)

    def _reject(self, key: tuple, request_id: str, code: str,
                message: str, now: float) -> None:
        """ 拒绝
        
        只发 result（status=rejected），不发 ack
        """
        # B407: a rejected request gets no ack, only the result.
        data = contract.result_data(request_id, "rejected", code, message)
        self.dedup.complete(key, data, now)
        self._emit("result", data, now)

    def _emit_result(self, data: dict) -> None:
        self._emit("result", data, self._now())

    def _send_error(self, code: str, message: str, request_id: str | None,
                    now: float) -> None:
        mark = self._error_marks.get(code, -1e9)
        if now - mark < ERROR_REPEAT_INTERVAL_S:
            return
        self._error_marks[code] = now
        self._emit("error", contract.error_data(code, message, request_id), now)

    def _emit_event(self, code: str, now: float, severity: str = "info",
                    task_id: str | None = None, detail: dict | None = None) -> None:
        if not self.config.events:
            return
        self._event_counter += 1
        data = {
            "id": "e-%04d" % self._event_counter,
            "code": code,
            "severity": severity,
            "at_ms": int(now * 1000),
        }
        if task_id is not None:
            data["task_id"] = task_id
        if detail is not None:
            data["detail"] = detail
        self._emit("event", data, now)

    # ----------------------------------------------------------------- tasks

    def _cancel_task(self, now: float, code: str, message: str) -> None:
        """ 取消当前 goto 任务
        
        停止物理模型里的任务 → 发 TASK_CANCELLED 事件 → 给原请求回 result{cancelled}
        """
        if self.task is None:
            return
        task, key = self.task, self._task_key
        task.cancel(self.physics)
        self._emit_event("TASK_CANCELLED", now, task_id=task.request_id)
        if key is not None:
            self._finish(key, task.request_id, "cancelled", code, message, now)
        self.task = None
        self._task_key = None

    def _update_task(self, now: float) -> None:
        """ goto 任务的推进
        
        每个 tick 推进一次 goto 任务：到达 → success；超时 → failed(TASK_TIMEOUT)；结束后清空 self.task
        """
        if self.task is None:
            return
        outcome = self.task.update(self.physics, now)
        if outcome == "arrived":
            task, key = self.task, self._task_key
            self._emit_event("TASK_ARRIVED", now, task_id=task.request_id)
            if key is not None:
                self._finish(key, task.request_id, "success", "ACCEPTED",
                             "arrived inside the acceptance radius", now)
            self.task = None
            self._task_key = None
        elif outcome == "timeout":
            task, key = self.task, self._task_key
            self._emit_event("TASK_FAILED", now, severity="warning",
                             task_id=task.request_id,
                             detail={"code": "TASK_TIMEOUT"})
            if key is not None:
                self._finish(key, task.request_id, "failed", "TASK_TIMEOUT",
                             "task exceeded its time limit", now)
            self.task = None
            self._task_key = None

    def _update_pending(self, now: float) -> None:
        """ 检查 takeoff / land 是否完成或者超时
        
        完成判据：takeoff = 进入 HOLD 且高度与目标相差 < 5 cm；land = 已落地。
        """
        for key, pending in list(self.pending.items()):
            if pending.kind == "takeoff":
                reached = (self.physics.mode == "HOLD"
                           and abs(self.physics.up - pending.target_altitude_m) < 0.05)
                if reached:
                    self._emit_event("TAKEOFF_COMPLETED", now,
                                     detail={"relative_altitude_m": round(self.physics.up, 2)})
                    self._finish(key, pending.request_id, "success", "ACCEPTED",
                                 "reached %.2f m" % self.physics.up, now)
                    self.pending.pop(key, None)
                    continue
            elif pending.kind == "land":
                if self.physics.landed and not self.physics.in_air:
                    self._emit_event("LANDING_COMPLETED", now)
                    self._finish(key, pending.request_id, "success", "ACCEPTED",
                                 "landed", now)
                    self.pending.pop(key, None)
                    continue
            if now > pending.deadline:
                # The agent could decide ("it did not finish"), so `failed` is
                # more useful than `unknown`; B406 only forbids silence.
                self._finish(key, pending.request_id, "failed", "EXECUTION_FAILED",
                             "%s did not finish within %.0f ms"
                             % (pending.kind, pending.timeout_s * 1000),
                             now)
                self.pending.pop(key, None)

    # ------------------------------------------------------------------ tick

    def tick(self, now: float) -> None:
        """ 由外部循环的周期调用

        每一拍按固定顺序做六件事：
            推进物理 → 采样状态 → 看门狗 → 推进任务 → 检查起降 → 发送到期报文。
        
        """
        dt = 0.0 if self._last_tick is None else max(0.0, now - self._last_tick)
        self._last_tick = now

        self.physics.tick(dt, now)
        self.state.sample(now)
        self._watch_lease(now)
        self._watch_velocity(now)
        self._update_task(now)
        self._update_pending(now)
        self._emit_due(now)

    def _watch_velocity(self, now: float) -> None:
        """ 看门狗
        
        速度样本超过窗口有效期没有更新 → 速度归零（通道保持打开，飞机悬停）
        """
        """B802: a sample is only valid inside its window; silence means hover."""
        if not self.physics.control_active or self._last_velocity_sample is None:
            return
        if now - self._last_velocity_sample <= self.windows.valid_s:
            return
        self._last_velocity_sample = None
        self.physics.zero_velocity()
        self._log_throttled("velocity-stale", now,
                            "no velocity sample for %.0f ms; zeroing",
                            self.windows.valid_s * 1000)

    def _watch_lease(self, now: float) -> None:
        """ 看门狗
        
        租约到期（3 s 没续）→ 取消任务、悬停、上报 AUTHORITY_LOST（只报一次）
        """
        if self.lease.lease is None or not self.lease.expired(now):
            return
        if self._lease_lost_reported:
            return
        self._lease_lost_reported = True
        LOGGER.warning("control lease expired; zeroing velocity and hovering")
        self._cancel_task(now, "TASK_PREEMPTED", "lease expired")
        self.physics.hover()
        self._emit_event("AUTHORITY_LOST", now, severity="warning")

    def _emit_due(self, now: float) -> None:
        """ 按各自的节奏发出到期的 hello / window / state """
        if not self._hello_confirmed or now - self._last_heartbeat > HEARTBEAT_SILENCE_BEFORE_REHELLO_S:
            self._hello_confirmed = False
            if now >= self._next_hello:
                self._emit_hello(now)
        if self.windows.due(now):
            self._emit("window", self.windows.issue(now), now)
        if now >= self._next_state:
            task_block = self.task.state_block(now) if self.task is not None else None
            self._emit("state", self.state.build(now, task_block=task_block), now)
            self._next_state = now + 1.0 / self.config.rates["state_hz"]

    # ------------------------------------------------------------------ wire
    def _emit_hello(self, now: float) -> None:
        """ 发 hello 
        
        内容来自 config.hello_data()
        """
        self._next_hello = now + 1.0 / self.config.rates["hello_hz"]
        self._emit("hello", self.config.hello_data(), now)

    def _emit(self, kind: str, data: dict, now: float) -> None:
        """ 所有报文的唯一出口
        
        序号自增 → 组装信封 → 自检 → 编码进 outbox。
        """
        self.sequence = self.sequence % contract.MAX_SEQUENCE + 1
        message = contract.build(kind, self.config.drone_id, self.session_id,
                                 self.sequence, int(now * 1000), data)
        contract.check_schema(message)
        contract.check_semantics(message)
        self._outbox.append(contract.encode(message))

    def _now(self) -> float:
        return self._last_tick if self._last_tick is not None else self._started_at

    def _log_throttled(self, key: str, now: float, message: str, *args) -> None:
        if now - self._log_marks.get(key, -1e9) < 5.0:
            return
        self._log_marks[key] = now
        LOGGER.info(message, *args)


def _loose_json(raw: bytes):
    import json
    try:
        return json.loads(raw.decode("utf-8", "replace"))
    except ValueError:
        return None
