"""Registry of vehicle agents; no transport or operator policy lives here."""

from __future__ import annotations

from .models import Address, DroneRecord


class DroneRegistry:
    """ 飞行器注册表：按 drone_id 保存每台飞机的 DroneRecord
    
    只负责"登记"和"在线判断"，不收发数据、没有定时器、没有自己的时钟，时间一律由调用方（HubControl）传入。

    Attributes:
        _records          字典，键是 drone_id，值是该飞机的 DroneRecord，一个 `drone_id` 同时只对应一条记录
        _offline_after_s  离线阈值（秒）。如果距离上次收到来自该飞机的报文，超过这个时间，就判定为离线
    """
    def __init__(self, offline_after_s: float = 3.0) -> None:
        self._records: dict[str, DroneRecord] = {}
        self._offline_after_s = offline_after_s

    def get(self, drone_id: str) -> DroneRecord | None:
        """按 drone_id 取记录；没登记过则返回 None。"""
        return self._records.get(drone_id)

    def all(self) -> list[DroneRecord]:
        """返回所有记录的列表副本（快照、心跳、可靠性检查都会遍历它）。"""
        return list(self._records.values())

    def online(self, record: DroneRecord, now: float) -> bool:
        """ 判断飞行器是否在线

        依据是 `record.last_seen_at`: `control.receive_agent` 每收到该飞机的一条合法报文（window / state / event 等），就刷新这个参数，所以这里的 "在线" 等于 "最近 `offline_after_s` 秒内收到过它的合法报文"，不只是心跳。
        
        Args:
            record: 要判断的飞机记录
            now:    HubControl 传入的单调时钟（time.monotonic），不受系统改时间影响（B204）
        """
        return now - record.last_seen_at <= self._offline_after_s           

    def register_hello(self, message: dict, address: Address,
                       now: float) -> tuple[DroneRecord, bool]:
        """ 登记一架飞机
        
        需要判断是新飞机、重复 hello、身份冲突还是重启接管。

        B103: 新会话会使旧租约、旧状态和所有未完成请求失效。
        B104: 另一个地址上的第二个活跃会话是"冲突"，不是对人类控制目标的
              隐式改派。

        Args:
            message:    已通过 contract 校验的 hello 报文，用到 drone_id、session_id 和 data
            address:    数据报的实际源地址 (ip, port)
            now:        单调时钟

        Returns:
            record:    该 drone_id 对应的完整 DroneRecord（地址、会话、租约、
                       状态、待决请求、事件历史等，不只是身份信息）
            restarted: 只有"已有记录被新会话接管"时才为 True。首次登记、
                       重复 hello、身份冲突都返回 False。调用方据此把旧会话
                       遗留的 pending 请求标成 RESULT_UNKNOWN
        """
        
        drone_id, session_id = message["drone_id"], message["session_id"]

        record = self._records.get(drone_id)

        # 1. 首次见到这个 drone_id：新建记录并保存。
        #    restarted=False（这是第一次，不算重启）
        if record is None:
            record = DroneRecord(drone_id, address, session_id, message["data"], now)
            self._records[drone_id] = record
            return record, False

        # 2. 已登记过该飞机。session_id 是 agent 进程每次启动生成的 uuid，
        #    不同说明 agent 进程重新启动过
        restarted = session_id != record.agent_session_id

        # 2.1 身份冲突（B104）：会话不同，旧会话仍在线（3 s 内有报文），且源地址也不同 —— 说明同一个 drone_id 有两台机器同时在线。
        #     只登记冲突地址，不动记录里原有的会话、地址和租约；
        #     record.conflicted 变 True 后 Hub 会拒绝授权并停发心跳。
        #     注意：这里会刷新 last_seen_at，冲突方持续发 hello 会让这条记录一直显示在线，冲突因此不会自动解除，除非冲突方自己静默 3 s 以上。
        if restarted and self.online(record, now) and address != record.address:
            record.conflict_addresses.add(address)
            record.last_seen_at = now
            return record, False

        # 2.2 重启接管（B103）：会话不同，并且旧会话已离线，或者来自同一个源地址（例如 Ctrl-C 后用同端口重启）。
        #     清空所有会话相关状态： 窗口、租约、操作者、状态、冲突标记、待决请求。
        #     events / results / last_error 这类历史记录保留。
        if restarted:
            record.address = address
            record.agent_session_id = session_id
            record.hello = message["data"]
            record.latest_window_id = None
            record.latest_window_at = None
            record.lease_id = None
            record.operator_id = None
            record.lease_granted_at = None
            record.state = None
            record.state_at = None
            record.conflict_addresses.clear()
            record.pending.clear()
        else:
            # 3. 同一会话的重复 hello：agent 在收到第一个心跳之前每秒重发一次（B101）。
            #    drone_id 和 session_id 都与记录一致，只刷新地址和 hello 内容，租约和状态保持不变。
            #    注意：这里不检查地址是否变化，同会话换地址会直接改记录的地址。
            record.address = address
            record.hello = message["data"]

        # 2.2 和 3 共用：刷新最后可见时间
        record.last_seen_at = now
        return record, restarted
