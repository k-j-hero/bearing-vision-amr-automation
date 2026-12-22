"""Use the project's STS3215 transport locally on Jetson, without reconfiguration."""

import subprocess
import time
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

from so101 import AXES, CAL, PORT, check, identify, require

IDS = tuple(CAL[a]["id"] for a in AXES)


@dataclass(frozen=True)
class Calibration:
    id: int
    drive_mode: int
    homing_offset: int
    range_min: int
    range_max: int


def signed(raw, bit):
    sign = 1 << bit
    require(0 <= raw < 2 * sign, "서보 부호 범위 오류")
    return sign - raw if raw & sign else raw


class JetsonBus:
    def __init__(self, transport, period, *, allow_goals=False):
        self.transport = transport
        self.period = period
        self.allow_goals = allow_goals

    @property
    def port(self):
        return self.transport.port.port

    def frames(self):
        return self.transport.sample_frames(IDS, time.monotonic() + self.period)

    def read_calibration(self):
        return {
            axis: Calibration(s.motor_id, 0, signed(s.homing_raw, 11), s.low, s.high)
            for axis, (s, _) in zip(AXES, self.frames(), strict=True)
        }

    def sync_read(self, key, *, normalize):
        require(normalize is False, "원시 레지스터만 사용")
        result = {}
        for axis, (s, payload) in zip(AXES, self.frames(), strict=True):
            # field_arm validates model, ID, mode, status and checksum on each read.
            # Payload starts at register 3. STS3215 load uses sign bit 10.
            result[axis] = {
                "Present_Position": s.tick, "Goal_Position": s.goal,
                "Goal_Time": s.goal_time, "Goal_Velocity": signed(s.speed, 15),
                "Acceleration": s.acceleration, "Moving": int(s.moving),
                "Torque_Enable": int(s.torque), "Phase": payload[18 - 3],
                "Status": payload[65 - 3], "Operating_Mode": payload[33 - 3],
                "Present_Load": signed(int.from_bytes(payload[60 - 3:62 - 3], "little"), 10),
            }[key]
        return result

    def sync_write(self, key, row, *, normalize):
        require(self.allow_goals and key == "Goal_Position" and normalize is False
                and set(row) == set(AXES), "목표 전송 금지")
        ticks = check([row[a] for a in AXES])
        self.transport._positions(IDS, ticks, time.monotonic() + self.period)


@contextmanager
def device(*, allow_goals=False):
    import serial
    from bearing_workcell import field_arm as arm

    require(tuple(AXES) == arm.ARM and arm._FIRST == 3 and arm._LAST == 66, "판독 형식 불일치")
    require(Path(PORT).is_char_device(), "SO-101 고유 포트 없음")
    require(subprocess.run(["fuser", PORT]).returncode == 1, "소암 포트 점유 확인 필요")
    period = arm._period()
    with serial.Serial(PORT, baudrate=arm._BAUD, timeout=period, write_timeout=period,
                       exclusive=True) as port:
        bus = JetsonBus(arm._Bus(port), period, allow_goals=allow_goals)
        identify(bus)
        yield bus
