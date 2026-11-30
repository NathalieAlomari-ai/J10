"""Runtime configuration for the MAVLink bridge.

Every field can be overridden by an environment variable prefixed ``J10_BRIDGE_`` (see
``from_env``), which is how the systemd unit in ``systemd/j10-mavlink-bridge.service``
configures it. Kept as a plain dataclass — no YAML/JSON config library — because the only
consumer is a single process on a Pi Zero 2W and every extra dependency is something that
has to be cross-built or vendored for armv7/aarch64.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, fields
from typing import Any


def _bool(v: str) -> bool:
    return v.strip().lower() in ("1", "true", "yes", "on")


@dataclass(frozen=True)
class BridgeConfig:
    # --- Link to the CUAV V7 Nano -----------------------------------------------------
    # /dev/ttyACM0 is the FC on USB (what ./run.sh bridge picks when it's plugged in).
    # /dev/serial0 is the Pi's UART pins (see README "Wiring" for the raspi-config steps
    # that free it from the login console). Any pymavlink connection string works.
    serial_port: str = "/dev/serial0"
    # For a UART only (USB ignores it): must match the FC port's baud, e.g. PX4
    # SER_TEL2_BAUD=921600 for TELEM2. See docs/fc_setup.md.
    baud: int = 921_600
    mavlink_source_system: int = 1
    # MAV_COMP_ID_ONBOARD_COMPUTER (191) — identifies this process as a companion computer
    # rather than the autopilot itself. https://mavlink.io/en/messages/common.html#MAV_COMPONENT
    mavlink_source_component: int = 191

    # --- Setpoint streaming --------------------------------------------------------------
    # PX4 leaves Offboard after COM_OF_LOSS_T (default 1 s) without setpoints, and
    # ArduPilot's Guided watchdog after ~3 s. 20 Hz is a wide margin on both, and cheap.
    setpoint_rate_hz: float = 20.0
    heartbeat_rate_hz: float = 1.0
    # MAV_FRAME_BODY_NED — body-relative velocity. PX4 accepts it for velocity setpoints
    # (rotated by the current yaw). Some ArduPilot releases prefer
    # MAV_FRAME_BODY_OFFSET_NED (9) instead.
    coordinate_frame: int = 8  # MAV_FRAME_BODY_NED

    # --- Shared-memory adapter to the CV node --------------------------------------------
    shm_name: str = "j10_cv_cmd"
    # A command older than this is not trusted, even if the CV node is still technically
    # alive — this is what bounds "how stale can a velocity command be before we stop
    # trusting the world model behind it".
    cv_stale_timeout_s: float = 0.25
    # How many times to retry a shared-memory read that raced a torn write before giving up
    # for this cycle and treating the command as missing (fails safe, not blocking).
    shm_read_retries: int = 5

    # --- Failsafe ---------------------------------------------------------------------
    # No HEARTBEAT from the FC within this window means the serial link itself is suspect;
    # the bridge stops trusting target_system/target_component and tries to reconnect.
    fc_link_timeout_s: float = 3.0

    # --- Braking under RC: forward the CV node's obstacle scan ----------------------------
    # Sends what the camera sees ahead to the FC as OBSTACLE_DISTANCE, so PX4's collision
    # prevention brakes the pilot's stick input in Position mode. The FC side has to be
    # set up for it: docs/fc_setup.md (CP_DIST, CP_GO_NO_DATA, ...).
    rc_brake_enabled: bool = True
    obstacle_shm_name: str = "j10_cv_obstacles"
    # A scan older than this is not trusted, and the bridge reports "can't see" instead.
    # Under the FC's own 0.5 s proximity timeout (PX4 and ArduPilot alike), so it never
    # sees a gap.
    obstacle_stale_timeout_s: float = 0.4
    # "Can't see" (no fresh scan) is reported as an obstacle at this distance across this
    # arc ahead -- the same as cv_node's brake_distance_m / camera_hfov_deg /
    # proximity_bin_deg defaults. Used only until the first scan arrives; after that, the
    # last scan's own arc is reused. The distance must equal PX4's CP_DIST.
    obstacle_failsafe_distance_m: float = 1.5
    obstacle_failsafe_hfov_deg: float = 53.0
    obstacle_failsafe_bin_deg: float = 5.0

    # --- Indoor PT1 velocity envelope (independent of whatever the CV node asks for) -----
    # Conservative bench/tethered-testing limits. Raise
    # only after each envelope has flown clean.
    max_horizontal_speed_mps: float = 0.6
    max_vertical_speed_mps: float = 0.4
    max_yaw_rate_rps: float = 0.6

    # --- Safety posture -----------------------------------------------------------------
    # This bridge NEVER arms the vehicle and, by default, never changes flight mode either
    # — matching the project's standing rule that a human on the transmitter (the ELRS
    # link in the BOM) holds arming/mode authority. See README "Safety posture".
    # True: on connecting, ask for the mode that follows this bridge's velocity commands
    # (Offboard on PX4, Guided on ArduPilot).
    auto_request_offboard_mode: bool = False

    log_level: str = "INFO"

    @classmethod
    def from_env(cls, prefix: str = "J10_BRIDGE_") -> "BridgeConfig":
        kwargs: dict[str, Any] = {}
        for f in fields(cls):
            env_name = prefix + f.name.upper()
            raw = os.environ.get(env_name)
            if raw is None:
                continue
            if f.type in (int, "int"):
                kwargs[f.name] = int(raw)
            elif f.type in (float, "float"):
                kwargs[f.name] = float(raw)
            elif f.type in (bool, "bool"):
                kwargs[f.name] = _bool(raw)
            else:
                kwargs[f.name] = raw
        return cls(**kwargs)

    @property
    def setpoint_period_s(self) -> float:
        return 1.0 / self.setpoint_rate_hz

    @property
    def heartbeat_period_s(self) -> float:
        return 1.0 / self.heartbeat_rate_hz
