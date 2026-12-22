"""Restore six Feetech calibration records with torque off and verified readback."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

import serial
import scservo_sdk as sdk
from bearing_workcell import field_arm as arm

PORT = Path("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B14030035-if00")
IDS = tuple(range(1, 7))
REGISTERS = {"homing_offset": 31, "range_min": 9, "range_max": 11}
LOCK = 55


def read_file(path):
    doc = json.loads(path.read_text())
    if set(doc) != set(arm.ARM):
        raise ValueError("6축 이름 불일치")
    for index, axis in enumerate(arm.ARM, 1):
        row = doc[axis]
        if set(row) != {"id", "drive_mode", *REGISTERS} or any(type(v) is not int for v in row.values()):
            raise ValueError(f"{axis} 보정 파일 형식 오류")
        if (row["id"], row["drive_mode"]) != (index, 0):
            raise ValueError(f"{axis} ID 또는 방향 불일치")
        if not (-2047 <= row["homing_offset"] <= 2047 and 0 <= row["range_min"] < row["range_max"] <= 4095):
            raise ValueError(f"{axis} 보정 범위 오류")
    return doc


def snapshot(bus):
    frames = bus.sample_frames(IDS, time.monotonic() + 0.35)
    observed, states, locks = {}, [], {}
    for axis, (state, data) in zip(arm.ARM, frames, strict=True):
        if state.torque or state.moving:
            raise ValueError(f"{axis} 정지 및 토크 OFF 필요")
        raw = state.homing_raw
        if raw >= 4096 or data[LOCK - arm._FIRST] not in (0, 1):
            raise ValueError(f"{axis} 보정 또는 잠금 응답 오류")
        offset = 2048 - raw if raw & 2048 else raw
        observed[axis] = dict(id=state.motor_id, drive_mode=0, homing_offset=offset,
                              range_min=state.low, range_max=state.high)
        states.append(state)
        locks[state.motor_id] = data[LOCK - arm._FIRST]
    return observed, states, locks


def write_checked(handler, channel, servo_id, address, value, width):
    channel.ser.reset_input_buffer()
    write = handler.write1ByteTxRx if width == 1 else handler.write2ByteTxRx
    status, error = write(channel, servo_id, address, value)
    if status != sdk.COMM_SUCCESS or error:
        raise OSError(f"ID {servo_id} address {address}, status {status}, error {error}")
    time.sleep(0.02)


def write_axis(bus, handler, channel, row, lock_state):
    servo_id = row["id"]
    snapshot(bus)
    restore_lock = False
    try:
        if lock_state:
            restore_lock = True
            write_checked(handler, channel, servo_id, LOCK, 0, 1)
        for field, address in REGISTERS.items():
            value = row[field]
            if field == "homing_offset" and value < 0:
                value = 2048 - value
            write_checked(handler, channel, servo_id, address, value, 2)
    finally:
        if restore_lock:
            write_checked(handler, channel, servo_id, LOCK, lock_state, 1)


def restore(port, before, requested, baseline_path, target_path):
    bus = arm._Bus(port)
    channel = sdk.PortHandler(port.port)
    channel.ser = port
    channel.tx_time_per_byte = 0.01
    handler = sdk.PacketHandler(0)
    initial, states, original_locks = snapshot(bus)
    again, again_states, again_locks = snapshot(bus)
    if initial != before or again != before or original_locks != again_locks:
        raise ValueError("라이브 보정값이 백업과 다릅니다")
    if any(abs(a.tick-b.tick) > 2 for a,b in zip(states, again_states, strict=True)):
        raise ValueError("축 정지 표본 불일치")
    if read_file(baseline_path) != before or read_file(target_path) != requested:
        raise ValueError("A1 기준 또는 요청 파일 변경")
    expected_ticks = {}
    for axis, state in zip(arm.ARM, states, strict=True):
        row = requested[axis]
        tick = (state.tick + before[axis]["homing_offset"] - row["homing_offset"]) % 4096
        # This operation writes calibration while all torque is off.
        # The separate teach command still requires its 8-tick guard.
        if not row["range_min"] <= tick <= row["range_max"]:
            raise ValueError(f"{axis} 새 범위에서 정지 자세 여유 부족")
        expected_ticks[axis] = tick
    touched = []
    temp = None
    try:
        for axis in arm.ARM:
            touched.append(axis)
            row = requested[axis]
            write_axis(bus, handler, channel, row, original_locks[row["id"]])
            observed, _, _ = snapshot(bus)
            if observed[axis] != row:
                raise ValueError(f"{axis} 기록과 다시 읽은 값 불일치")
            print(axis, "write verified", flush=True)
        observed, end_states, end_locks = snapshot(bus)
        if observed != requested or end_locks != original_locks:
            raise ValueError("6축 보정 또는 잠금 불일치")
        if any(abs(v.tick-expected_ticks[axis]) > 3 for axis,v in zip(arm.ARM,end_states,strict=True)):
            raise ValueError("변경 후 예상 위치 불일치")
        if read_file(baseline_path) != before:
            raise ValueError("A1 파일이 작업 중 변경됐습니다")
        with tempfile.NamedTemporaryFile(dir=baseline_path.parent, prefix=".cal-", delete=False) as fp:
            temp = Path(fp.name)
            fp.write(target_path.read_bytes())
            fp.flush()
            os.fsync(fp.fileno())
        temp.chmod(baseline_path.stat().st_mode & 0o777)
        if read_file(temp) != observed:
            raise ValueError("동기화할 파일과 실물 판독값 불일치")
        os.replace(temp, baseline_path)
        temp = None
        return observed, end_states, end_locks
    except BaseException:
        for axis in reversed(touched):
            row = before[axis]
            try:
                write_axis(bus, handler, channel, row, original_locks[row["id"]])
            except Exception as exc:
                print(f"ROLLBACK ERROR {axis} {exc}", flush=True)
        try:
            observed, _, locks = snapshot(bus)
            print("ROLLBACK", "verified" if observed == before and locks == original_locks else "incomplete", flush=True)
        except Exception as exc:
            print("ROLLBACK readback failed", exc, flush=True)
        raise
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("backup", type=Path)
    parser.add_argument("current", type=Path)
    args = parser.parse_args()
    before = read_file(args.backup / "motors-calibration-before.json")
    request = args.backup / "requested.json"
    requested = read_file(request)
    if not PORT.is_char_device() or subprocess.run(["fuser", str(PORT)]).returncode != 1:
        raise RuntimeError("소암 USB 포트 미확인 또는 사용 중")
    with serial.Serial(str(PORT), baudrate=arm._BAUD, timeout=0.05,
                       write_timeout=0.05, exclusive=True) as port:
        observed, states, locks = restore(port, before, requested, args.current, request)
        print(json.dumps(dict(calibration=observed, positions={axis:s.tick for axis,s in zip(arm.ARM,states,strict=True)},
                              torque_off=True, locks=locks), indent=2))


if __name__ == "__main__":
    main()
