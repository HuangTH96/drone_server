"""Wire-boundary models owned by the Hub."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Any

Address = tuple[str, int]

EVENT_HISTORY = 50
RESULT_HISTORY = 20


@dataclass
class PendingRequest:
    """One request the Hub has sent and is waiting to see finished."""

    request_id: str
    drone_id: str
    kind: str            # "authority" | "discrete" | "task"
    action: str          # grant/revoke or the command action
    operator_id: str | None
    wire: bytes
    created_at: float
    last_sent_at: float
    attempts: int = 1
    acknowledged: bool = False
    result: dict[str, Any] | None = None
    lease_id: str | None = None
    params: dict[str, Any] = field(default_factory=dict)

    @property
    def finished(self) -> bool:
        return self.result is not None


@dataclass
class DroneRecord:
    drone_id: str
    address: Address
    agent_session_id: str
    hello: dict[str, Any]
    last_seen_at: float                         # control.receive_agent 受到一条报文就会刷新该参数，用于记录和飞机最新一次通话时间

    latest_window_id: str | None = None
    latest_window_at: float | None = None
    window_valid_for_s: float = 0.3

    lease_id: str | None = None
    operator_id: str | None = None
    lease_granted_at: float | None = None
    lease_ttl_s: float = 3.0
    last_heartbeat_at: float | None = None

    state: dict[str, Any] | None = None
    state_at: float | None = None

    events: deque = field(default_factory=lambda: deque(maxlen=EVENT_HISTORY))
    results: deque = field(default_factory=lambda: deque(maxlen=RESULT_HISTORY))
    last_error: dict[str, Any] | None = None

    pending: dict[str, PendingRequest] = field(default_factory=dict)
    conflict_addresses: set = field(default_factory=set)

    @property
    def conflicted(self) -> bool:
        return bool(self.conflict_addresses)

    @property
    def capabilities(self) -> dict[str, Any]:
        return self.hello.get("capabilities", {})

    @property
    def timing(self) -> dict[str, Any]:
        return self.hello.get("timing", {})

    def state_group(self, name: str) -> dict[str, Any] | None:
        if self.state is None:
            return None
        group = self.state.get(name)
        return group if isinstance(group, dict) else None

    def effective_age_ms(self, name: str, now: float) -> int | None:
        """Group age on the wire plus time spent in transit (B502)."""
        group = self.state_group(name)
        if group is None or self.state_at is None:
            return None
        age = group.get("age_ms")
        if age is None:
            return None
        return int(age + (now - self.state_at) * 1000.0)

    def state_is_fresh(self, now: float, name: str, ceiling_ms: int) -> bool:
        age = self.effective_age_ms(name, now)
        return age is not None and age <= ceiling_ms
