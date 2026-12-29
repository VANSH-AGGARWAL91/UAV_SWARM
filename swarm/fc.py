"""Link between a companion computer and its ArduPilot flight controller (MAVLink 2).

In simulation the other end is an ArduCopter SITL process on localhost. On a real drone only `write` and `poll`
change: the same bytes go through the serial port to the flight controller's TELEM2.

The autopilot keeps doing what it is good at (attitude, EKF, motor mixing, its own fail-safes). The companion
sends velocity set-points in GUIDED mode; if it stops sending, ArduPilot brakes after GUID_TIMEOUT and, without a
companion heartbeat, returns home by itself (FS_GCS_ENABLE).
"""
from __future__ import annotations

import math
import os

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402

from .config import PORT_FC, Config, udp_socket  # noqa: E402

GUIDED, LAND = 4, 9          # ArduCopter flight mode numbers
LINK_SYSID = 250           # MAV_GCS_SYSID in the parameter file: only the companion may command this autopilot
PREARM_OK = 0x10000000


class Autopilot:
    def __init__(self, me: int, cfg: Config):
        self.me, self.cfg = me, cfg
        self.sock = udp_socket(PORT_FC + me, 1 << 18)
        self.peer = None
        self.mav = mavlink.MAVLink(self, srcSystem=LINK_SYSID, srcComponent=191)
        self.mav.robust_parsing = True
        self.reset()

    def reset(self) -> None:
        self.x = self.y = self.z = self.vx = self.vy = self.vz = self.yaw = 0.0
        self.roll = self.pitch = 0.0
        self.armed = False
        self.fmode = -1
        self.landed = 0                     # 1 on ground, 2 in air
        self.prearm_ok = False
        self.refusal = ""                   # why the autopilot does not want to start, in its own words
        self.pack = 12.6                    # voltage at which the present battery was put in (simulation only)
        self.batt, self.volt, self.amp = 100, 0.0, 0.0
        self.sats = 0
        self.t_heartbeat = self.t_position = self.t_request = self.t_sent_hb = -1e9
        self.truth: tuple | None = None

    # ---- transport ---------------------------------------------------------------------------
    def write(self, buf: bytes) -> None:
        if self.peer:
            try:
                self.sock.sendto(buf, self.peer)
            except OSError:
                pass

    def poll(self, now: float) -> None:
        while True:
            try:
                data, self.peer = self.sock.recvfrom(4096)
            except BlockingIOError:
                return
            except OSError:                 # Windows reports a dead peer here; it may come back
                continue
            try:
                msgs = self.mav.parse_buffer(data) or []
            except mavlink.MAVError:
                continue
            for m in msgs:
                self._handle(m, now)

    # ---- telemetry ---------------------------------------------------------------------------
    def _handle(self, m, now: float) -> None:
        k = m.get_type()
        if k == "GLOBAL_POSITION_INT":
            if not m.lat and not m.lon:     # sent until the EKF has an origin
                return
            self.x, self.y = self.cfg.to_xy(m.lat * 1e-7, m.lon * 1e-7)
            self.z = m.alt / 1000.0 - self.cfg.site["alt"]
            self.vx, self.vy, self.vz = m.vy / 100.0, m.vx / 100.0, -m.vz / 100.0
            self.yaw = m.hdg / 100.0
            self.t_position = now
        elif k == "ATTITUDE":
            self.roll, self.pitch = m.roll, m.pitch
        elif k == "HEARTBEAT" and m.get_srcComponent() == 1:
            self.t_heartbeat = now
            self.armed = bool(m.base_mode & 128)
            self.fmode = m.custom_mode
        elif k == "SYS_STATUS":
            self.batt, self.volt, self.amp = m.battery_remaining, m.voltage_battery / 1000.0, m.current_battery / 100.0
            self.prearm_ok = bool(m.onboard_control_sensors_health & PREARM_OK)
        elif k == "EXTENDED_SYS_STATE":
            self.landed = m.landed_state
        elif k == "STATUSTEXT" and m.text.startswith("PreArm: "):
            self.refusal = m.text[8:]
        elif k == "GPS_RAW_INT":
            self.sats = m.satellites_visible
        elif k == "SIM_STATE":
            lat = m.lat_int * 1e-7 if getattr(m, "lat_int", 0) else m.lat
            lon = m.lon_int * 1e-7 if getattr(m, "lon_int", 0) else m.lon
            self.truth = (*self.cfg.to_xy(lat, lon), m.alt - self.cfg.site["alt"], m.ve, m.vn, -m.vd, now, m.roll, m.pitch)

    @property
    def online(self) -> bool:
        return self.t_position > 0

    def alive(self, now: float) -> bool:
        return now - self.t_heartbeat < 4.0

    @property
    def airborne(self) -> bool:
        return self.armed and (self.z > 1.0 or self.landed == 2)

    # ---- commands ----------------------------------------------------------------------------
    def tick(self, now: float) -> None:
        if now - self.t_sent_hb > 1.0:
            self.t_sent_hb = now
            self.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        if self.t_heartbeat > 0 and now - self.t_position > 2.0 and now - self.t_request > 2.0:
            self.t_request = now
            for msg, hz in ((mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10), (mavlink.MAVLINK_MSG_ID_ATTITUDE, 2),
                            (mavlink.MAVLINK_MSG_ID_SYS_STATUS, 1), (mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 2),
                            (mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 0.5), (mavlink.MAVLINK_MSG_ID_SIM_STATE, 5)):
                self.command(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg, 1e6 / hz)

    def command(self, cmd: int, *p) -> None:
        p = list(p) + [0] * (7 - len(p))
        self.mav.command_long_send(self.me, 1, cmd, 0, *p)

    def set_mode(self, mode: int) -> None:
        self.command(mavlink.MAV_CMD_DO_SET_MODE, 1, mode)

    def arm(self) -> None:
        self.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def disarm(self) -> None:
        self.command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    def takeoff(self, alt: float) -> None:
        self.command(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)

    def velocity(self, ve: float, vn: float, vu: float, yaw_deg: float) -> None:
        self.mav.set_position_target_local_ned_send(
            0, self.me, 1, mavlink.MAV_FRAME_LOCAL_NED, 0b100111000111,
            0, 0, 0, vn, ve, -vu, 0, 0, 0, math.radians((yaw_deg + 180) % 360 - 180), 0)

    def set_param(self, name: str, value: float) -> None:
        self.mav.param_set_send(self.me, 1, name.encode(), float(value), mavlink.MAV_PARAM_TYPE_REAL32)

    def new_battery(self) -> None:
        """Simulation only: put in a full battery. The simulator fills its battery whenever it is told another voltage.
        ArduPilot's count of the used charge has to be set back as well. The count alone would leave the old battery inside."""
        self.pack = 12.59 if self.pack == 12.6 else 12.6
        self.set_param("SIM_BATT_VOLTAGE", self.pack)
        self.command(42651, 1, 100)
