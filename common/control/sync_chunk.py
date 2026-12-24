"""Wire validation and local lease records; never reads ROS or drives hardware."""

from dataclasses import dataclass

from .descriptor import SYNC_SCHEMA, _finite_number


def _integer(value, minimum=1):
    return type(value) is int and value >= minimum


def _name(value):
    return isinstance(value, str) and bool(value.strip())


def _vector(values, dof):
    if (not isinstance(values, (list, tuple)) or len(values) != dof
            or not all(_finite_number(v) for v in values)):
        raise ValueError("expected a finite measured vector in descriptor joint order")
    return tuple(map(float, values))


def identity(message):
    source, session, generation, chunk = (message.get(k) for k in ("source", "session_id", "generation", "chunk_id"))
    if _name(source) and _name(session) and _integer(generation) and _integer(chunk):
        return source, session, generation, chunk
    return None


@dataclass(frozen=True)
class Step:
    identity: tuple[str, str, int, int]
    seq: int
    index: int
    size: int
    deadline: int
    obs_stamp: int
    obs_state: tuple[float, ...]

    @classmethod
    def parse(cls, message, desc):
        ident = identity(message)
        chunk = message.get("chunk")
        if ident is None or not isinstance(chunk, dict):
            raise ValueError("invalid sync chunk identity or index")
        if type(message.get("dof")) is not int or message.get("gripper") is not None:
            raise ValueError("sync chunks must contain only the declared joint vector")
        index, size = chunk.get("index"), chunk.get("size")
        if not (_integer(index, 0) and _integer(size) and index < size <= desc.sync_chunk.max_exec_steps):
            raise ValueError("invalid chunk index or size")
        seq, stamp, obs, deadline = (message.get(k) for k in ("seq", "stamp_ms", "obs_stamp_ms", "chunk_deadline_ms"))
        if not (_integer(seq, 0) and _integer(obs) and _integer(stamp) and _integer(deadline) and obs <= stamp):
            raise ValueError("invalid sync seq, observation epoch or deadline")
        return cls(ident, seq, index, size, deadline, obs, _vector(message.get("obs_state"), desc.dof))

    @property
    def frozen(self):
        return self.size, self.deadline, self.obs_stamp, self.obs_state


@dataclass
class Lease:
    step: Step
    expires: int              # monotonic deadline fixed on admission
    activity: int             # monotonic, refreshed only by apply or bound progress
    after_wall: int           # feedback sampled strictly after apply/hold
    token: object | None = None
    reason: str | None = None

    def hold(self, reason, wall):
        self.reason = self.reason or reason
        self.after_wall = max(self.after_wall, wall)
        self.token = object()  # each new hold request needs new physical evidence

    def receipt(self, stamp):
        source, session, generation, chunk = self.step.identity
        result = dict(schema=SYNC_SCHEMA, kind="terminal", source=source, session_id=session,
                      generation=generation, chunk_id=chunk, status="aborted" if self.reason else "completed",
                      stationary=True, stamp_ms=stamp)
        if self.reason:
            result["reason"] = self.reason
        return result


@dataclass(frozen=True)
class Measured:
    stamp: int
    expires: int
    values: tuple[float, ...]
    ready: bool
    stationary: bool
    holder: str | None

    @classmethod
    def parse(cls, sample, dof, window, now, wall):
        if not isinstance(sample, dict) or sample.get("schema") != SYNC_SCHEMA or sample.get("kind") != "state":
            raise ValueError("not sync state feedback")
        stamp, ready, stationary, holder = (sample.get(k) for k in ("stamp_ms", "ready", "stationary", "holder"))
        if (not _integer(stamp) or not 0 <= wall - stamp < window or type(ready) is not bool
                or type(stationary) is not bool or "holder" not in sample or holder is not None and not _name(holder)):
            raise ValueError("invalid or stale sync state feedback")
        return cls(stamp, now + window - (wall - stamp), _vector(sample.get("values"), dof), ready, stationary, holder)

    def fresh(self, now, wall, window):
        return now < self.expires and 0 <= wall - self.stamp < window
