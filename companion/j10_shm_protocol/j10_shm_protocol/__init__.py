"""j10_shm_protocol — the shared-memory wire contract between the CV node and the MAVLink
bridge, standalone so neither side depends on the other's package.

This is the whole point of the "microservice" split: the CV node and the bridge are two
independent OS processes (possibly restarted independently, possibly written in different
languages later) that must hand off a tiny, high-frequency payload — (vx, vy, vz, yaw_rate)
— with the lowest latency the Pi Zero 2W can give us. POSIX shared memory
(``/dev/shm``, via :mod:`multiprocessing.shared_memory`) gets us a memcpy-speed handoff with
no serialization, no socket syscalls, and no broker process. Living in its own package means
the contract itself — not one service's internals — is the thing both `mavlink_bridge` and
`cv_node` import; either can be rewritten (even in another language) without the other
noticing, as long as this wire format doesn't move.

Wire format (36 bytes, little-endian, fixed layout — see ``_STRUCT``)
-----------------------------------------------------------------------
    offset  size  field          notes
    0       4     magic          b"J10C" as uint32, sanity check only
    4       4     seq            seqlock counter — even = stable, odd = write in progress
    8       8     timestamp_ns   time.monotonic_ns() when the CV node computed this command
    16      4     vx             body-frame forward velocity, m/s
    20      4     vy             body-frame right velocity, m/s
    24      4     vz             body-frame down velocity, m/s (NED: positive = descending)
    28      4     yaw_rate       rad/s, positive = clockwise viewed from above
    32      1     valid          1 = CV node asserts this command is safe to act on
    33      3     (padding)

Concurrency: seqlock, not a mutex
----------------------------------
A named POSIX mutex/semaphore shared across independently-started processes needs an extra
C-extension dependency (``posix_ipc`` or similar) that has no reason to exist on a Pi Zero
2W for a 36-byte payload. Instead we use the same lock-free pattern the Linux kernel and
DDS shared-memory transports (Cyclone DDS, iceoryx) use for
exactly this shape of problem:

  * writer sets seq to odd *before* touching the payload, writes the payload, then sets
    seq to the next even number:
  * reader reads seq, reads the payload, re-reads seq; if seq is odd, or the two reads of
    seq disagree, the read raced a write and is discarded (retried, bounded).

This never blocks either side, which matters more than perfect fairness here: a CV node
that stalls on a lock is worse than a bridge that occasionally discards one torn read and
tries again next cycle. Caveat: CPython gives us an atomic-enough contiguous memcpy per
``memoryview`` slice assignment, but there is no explicit memory fence — on paper, a
weakly-ordered ARM core could reorder the seq write relative to the payload write. In
practice this is single-writer/single-reader on the same SoC at ≤50 Hz with a payload this
small, which is the same risk profile these lock-free transports accept in production; if
that ever needs to be bulletproof, swap ``CVCommandWriter``/``CVCommandReader`` for a
version backed by ``posix_ipc.Semaphore`` without touching any caller.
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from multiprocessing import shared_memory
from typing import Optional

__all__ = [
    "CVCommand", "CVCommandReader", "CVCommandWriter", "SHM_SIZE",
    "ObstacleScan", "ObstacleScanReader", "ObstacleScanWriter", "OBSTACLE_BINS", "NO_DATA_CM",
    "REASON_CLEAR", "REASON_BLOCKED", "REASON_FEATURELESS", "REASON_PERSON",
    "REASON_PERSON_CHECK_UNAVAILABLE", "REASON_TEXT",
]
__version__ = "0.1.0"

_MAGIC = 0x4A313043  # b"J10C" read as a little-endian uint32
_STRUCT = struct.Struct("<IIQ4fB3x")  # magic, seq, timestamp_ns, vx,vy,vz,yaw_rate, valid
SHM_SIZE = _STRUCT.size  # 36 bytes
assert SHM_SIZE == 36

_SEQ_OFFSET = 4
_SEQ_STRUCT = struct.Struct("<I")


@dataclass(frozen=True)
class CVCommand:
    """One velocity/yaw-rate command as produced by the CV node."""

    timestamp_ns: int
    vx: float
    vy: float
    vz: float
    yaw_rate: float
    valid: bool

    def age_s(self, now_ns: Optional[int] = None) -> float:
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        return max(0.0, (now_ns - self.timestamp_ns) / 1e9)


class CVCommandWriter:
    """Used by the CV node. Kept in the same module as the reader because they're two
    halves of one contract and must never drift apart — this package's only job is that
    contract, not whichever service happens to call it."""

    def __init__(self, name: str = "j10_cv_cmd"):
        try:
            self._shm = shared_memory.SharedMemory(name=name, create=True, size=SHM_SIZE)
        except FileExistsError:
            # A previous, uncleanly-terminated process left the segment behind. Attach to
            # it rather than fail — this is a companion-computer service that gets
            # restarted by systemd, and /dev/shm survives a process crash.
            self._shm = shared_memory.SharedMemory(name=name, create=False)
        self._buf = self._shm.buf
        self._seq = 0
        _STRUCT.pack_into(self._buf, 0, _MAGIC, 0, 0, 0.0, 0.0, 0.0, 0.0, 0)

    def write(self, vx: float, vy: float, vz: float, yaw_rate: float, valid: bool = True) -> None:
        self._seq += 1  # odd: writer in progress
        _SEQ_STRUCT.pack_into(self._buf, _SEQ_OFFSET, self._seq)
        _STRUCT.pack_into(
            self._buf, 0,
            _MAGIC, self._seq, time.monotonic_ns(),
            float(vx), float(vy), float(vz), float(yaw_rate),
            1 if valid else 0,
        )
        self._seq += 1  # even: stable
        _SEQ_STRUCT.pack_into(self._buf, _SEQ_OFFSET, self._seq)

    def close(self) -> None:
        self._shm.close()

    def unlink(self) -> None:
        """Remove the segment from /dev/shm. Call on clean shutdown of the CV node."""
        self._shm.unlink()


def _attach_reader(name: str) -> shared_memory.SharedMemory:
    """Attach to an existing segment as a reader that doesn't own it.

    Python's resource tracker treats every SharedMemory it sees as owned and unlinks it
    when the process exits, so a bridge restart would delete the camera node's live
    segment out from under it (and the new bridge would find "no camera data" until the
    node restarted too). Python 3.13+ can opt out (track=False); older ones are told to
    forget it right after attaching.
    """
    try:
        return shared_memory.SharedMemory(name=name, create=False, track=False)
    except TypeError:  # Python < 3.13: no track argument
        shm = shared_memory.SharedMemory(name=name, create=False)
        try:
            from multiprocessing import resource_tracker
            resource_tracker.unregister(shm._name, "shared_memory")  # noqa: SLF001
        except Exception:
            pass
        return shm


# A reader holds on to the segment it attached to. When the CV node restarts it unlinks
# that segment and creates a new one under the same name, and the old mapping then just
# stops changing: without this, the bridge would read a frozen, ever older scan forever
# and brake on "camera data stale" until it too was restarted. So when what a reader sees
# has been stale (or unreadable) for this long, it detaches and attaches afresh on the
# next read. If nothing was replaced, that re-reads the same segment: one cheap syscall.
REATTACH_AFTER_S = 0.5

# Between read retries when a read collides with a write (the writer takes microseconds,
# so a short pause lets it finish instead of retrying into the same write).
_RETRY_PAUSE_S = 0.0002


class CVCommandReader:
    """Used by the bridge. Attaches lazily and tolerates the CV node not being up yet —
    that state is indistinguishable from "CV node crashed" and both must fail safe."""

    def __init__(self, name: str = "j10_cv_cmd", max_retries: int = 5):
        self._name = name
        self._max_retries = max_retries
        self._shm: Optional[shared_memory.SharedMemory] = None
        self._bad_since: Optional[float] = None  # monotonic: when reads went stale/bad
        self._last_good = None  # the last complete read: stands in for one that collided

    def _ensure_attached(self) -> bool:
        if self._shm is not None:
            return True
        try:
            self._shm = _attach_reader(self._name)
        except FileNotFoundError:
            return False
        if self._shm.size < SHM_SIZE:
            # Stale/incompatible segment from a different protocol version — never trust it.
            self._shm.close()
            self._shm = None
            return False
        return True

    def read(self) -> Optional[CVCommand]:
        """Returns the latest command, or ``None`` if the CV node isn't up, the segment is
        unreadable, or every retry raced a torn write. Callers must treat ``None`` exactly
        like a stale command — this is the failure mode the bridge's failsafe covers."""
        if not self._ensure_attached():
            return None
        cmd = self._read_once()
        self._bad_since = _reattach_if_stuck(self, cmd, self._bad_since)
        return cmd

    def _read_once(self) -> Optional[CVCommand]:
        buf = self._shm.buf
        for attempt in range(self._max_retries):
            if attempt:
                time.sleep(_RETRY_PAUSE_S)
            seq1 = _SEQ_STRUCT.unpack_from(buf, _SEQ_OFFSET)[0]
            if seq1 % 2 == 1:
                continue  # writer mid-update
            magic, _seq, ts_ns, vx, vy, vz, yaw_rate, valid = _STRUCT.unpack_from(buf, 0)
            seq2 = _SEQ_STRUCT.unpack_from(buf, _SEQ_OFFSET)[0]
            if seq1 != seq2:
                continue  # writer started a new update mid-read
            if magic != _MAGIC:
                return None
            self._last_good = CVCommand(ts_ns, vx, vy, vz, yaw_rate, bool(valid))
            return self._last_good
        return self._last_good  # every try collided with a write: the last complete one

    def close(self) -> None:
        if self._shm is not None:
            self._shm.close()
            self._shm = None


# =========================================================================================
# Obstacle scan: what the CV node sees ahead, as distances, for RC-flight braking
# =========================================================================================
#
# The velocity command above only matters in OFFBOARD, where the Pi flies. When the pilot
# flies by RC, PX4 ignores it. What PX4 *does* act on in Position mode is its Collision
# Prevention, fed by obstacle data: "obstacle at this angle, this far away". This second
# segment carries exactly that, from the CV node to the bridge, which forwards it as a
# MAVLink OBSTACLE_DISTANCE message. PX4 then brakes the pilot's stick input.
#
# Same seqlock scheme as the command segment, separate segment (``j10_cv_obstacles``) so
# neither contract's layout moves when the other changes.
#
#     offset  size  field             notes
#     0       4     magic             b"J10O" as uint32
#     4       4     seq               seqlock counter
#     8       8     timestamp_ns      time.monotonic_ns() of the frame behind this scan
#     16      4     angle_offset_deg  angle of bin 0's center; 0 = straight ahead, + = right
#     20      4     increment_deg     angle between bin centers
#     24      2     min_distance_cm   OBSTACLE_DISTANCE.min_distance
#     26      2     max_distance_cm   OBSTACLE_DISTANCE.max_distance
#     28      1     reason            why the nearest obstacle is there (REASON_*)
#     29      3     (padding)
#     32      144   distances_cm      72 x uint16, OBSTACLE_DISTANCE semantics:
#                                     NO_DATA_CM = bin not covered by the camera,
#                                     max_distance_cm + 1 = covered, nothing there

OBSTACLE_BINS = 72  # fixed by the MAVLink OBSTACLE_DISTANCE message
NO_DATA_CM = 0xFFFF  # UINT16_MAX: "unknown / not used" in OBSTACLE_DISTANCE

REASON_CLEAR = 0
REASON_BLOCKED = 1  # edges everywhere: too cluttered to see a way through
REASON_FEATURELESS = 2  # no edges anywhere: blank wall up close, covered lens, darkness
REASON_PERSON = 3
REASON_PERSON_CHECK_UNAVAILABLE = 4  # detector lagging or thermally paused
REASON_TEXT = {
    REASON_CLEAR: "path clear",
    REASON_BLOCKED: "obstacle ahead",
    REASON_FEATURELESS: "can't see (blank view)",
    REASON_PERSON: "person ahead",
    REASON_PERSON_CHECK_UNAVAILABLE: "person check unavailable",
}

_OBS_MAGIC = 0x4A31304F  # b"J10O" read as a little-endian uint32
_OBS_STRUCT = struct.Struct(f"<IIQffHHB3x{OBSTACLE_BINS}H")
OBSTACLE_SHM_SIZE = _OBS_STRUCT.size
assert OBSTACLE_SHM_SIZE == 176


@dataclass(frozen=True)
class ObstacleScan:
    timestamp_ns: int
    angle_offset_deg: float
    increment_deg: float
    min_distance_cm: int
    max_distance_cm: int
    reason: int
    distances_cm: tuple  # OBSTACLE_BINS uint16 values

    def age_s(self, now_ns: Optional[int] = None) -> float:
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        return max(0.0, (now_ns - self.timestamp_ns) / 1e9)


def _attach_or_create(name: str, size: int) -> shared_memory.SharedMemory:
    try:
        return shared_memory.SharedMemory(name=name, create=True, size=size)
    except FileExistsError:
        # Left behind by a crashed writer: reuse it (see CVCommandWriter).
        return shared_memory.SharedMemory(name=name, create=False)


class ObstacleScanWriter:
    """Used by the CV node."""

    def __init__(self, name: str = "j10_cv_obstacles"):
        self._shm = _attach_or_create(name, OBSTACLE_SHM_SIZE)
        self._buf = self._shm.buf
        self._seq = 0
        _OBS_STRUCT.pack_into(self._buf, 0, _OBS_MAGIC, 0, 0, 0.0, 0.0, 0, 0, REASON_CLEAR,
                              *([NO_DATA_CM] * OBSTACLE_BINS))

    def write(self, angle_offset_deg: float, increment_deg: float, min_distance_cm: int,
              max_distance_cm: int, distances_cm, reason: int = REASON_CLEAR,
              timestamp_ns: Optional[int] = None) -> None:
        distances = [int(d) for d in distances_cm][:OBSTACLE_BINS]
        distances += [NO_DATA_CM] * (OBSTACLE_BINS - len(distances))
        self._seq += 1  # odd: writer in progress
        _SEQ_STRUCT.pack_into(self._buf, _SEQ_OFFSET, self._seq)
        _OBS_STRUCT.pack_into(
            self._buf, 0,
            _OBS_MAGIC, self._seq,
            time.monotonic_ns() if timestamp_ns is None else timestamp_ns,
            float(angle_offset_deg), float(increment_deg),
            int(min_distance_cm), int(max_distance_cm), int(reason),
            *distances,
        )
        self._seq += 1  # even: stable
        _SEQ_STRUCT.pack_into(self._buf, _SEQ_OFFSET, self._seq)

    def close(self) -> None:
        self._shm.close()

    def unlink(self) -> None:
        self._shm.unlink()


class ObstacleScanReader:
    """Used by the bridge. ``None`` means "no scan": treat it like a stale one."""

    def __init__(self, name: str = "j10_cv_obstacles", max_retries: int = 5):
        self._name = name
        self._max_retries = max_retries
        self._shm: Optional[shared_memory.SharedMemory] = None
        self._bad_since: Optional[float] = None  # monotonic: when reads went stale/bad
        self._last_good = None  # the last complete read: stands in for one that collided

    def read(self) -> Optional[ObstacleScan]:
        if self._shm is None:
            try:
                self._shm = _attach_reader(self._name)
            except FileNotFoundError:
                return None
            if self._shm.size < OBSTACLE_SHM_SIZE:
                self._shm.close()
                self._shm = None
                return None
        scan = self._read_once()
        self._bad_since = _reattach_if_stuck(self, scan, self._bad_since)
        return scan

    def _read_once(self) -> Optional[ObstacleScan]:
        buf = self._shm.buf
        for attempt in range(self._max_retries):
            if attempt:
                time.sleep(_RETRY_PAUSE_S)
            seq1 = _SEQ_STRUCT.unpack_from(buf, _SEQ_OFFSET)[0]
            if seq1 % 2 == 1:
                continue
            fields_ = _OBS_STRUCT.unpack_from(buf, 0)
            seq2 = _SEQ_STRUCT.unpack_from(buf, _SEQ_OFFSET)[0]
            if seq1 != seq2:
                continue
            magic, _seq, ts_ns, offset, increment, min_cm, max_cm, reason = fields_[:8]
            if magic != _OBS_MAGIC or ts_ns == 0:
                return None  # never written
            self._last_good = ObstacleScan(ts_ns, offset, increment, min_cm, max_cm, reason, tuple(fields_[8:]))
            return self._last_good
        # Every try collided with a write. The last complete scan stands in: its age keeps
        # growing, so the staleness timeout still catches a writer that really stopped.
        # Before, this returned None: a 0.1 s "no camera data" blip on a healthy link.
        return self._last_good

    def close(self) -> None:
        if self._shm is not None:
            self._shm.close()
            self._shm = None


def _reattach_if_stuck(reader, result, bad_since: Optional[float]) -> Optional[float]:
    """For both readers: tracks how long ``result`` has been missing or stale and, past
    ``REATTACH_AFTER_S``, detaches ``reader`` so its next read attaches afresh (see
    REATTACH_AFTER_S). Returns the new ``bad_since``."""
    if result is not None and result.age_s() <= REATTACH_AFTER_S:
        return None
    now = time.monotonic()
    if bad_since is None:
        return now
    if now - bad_since >= REATTACH_AFTER_S:
        reader.close()
        return None
    return bad_since
