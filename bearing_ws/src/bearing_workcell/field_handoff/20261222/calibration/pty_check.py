import json
import os
from pathlib import Path
import pty
import shutil
import struct
import tempfile
import threading
import tty

import serial
from restore_calibration import restore, IDS, arm, snapshot


def run(fail=False):
    here = Path(__file__).resolve().parent
    before = json.loads((here / "motors-calibration-before.json").read_text())
    request = here / "requested.json"
    requested = json.loads(request.read_text())
    raw = json.loads((here / "motors-raw-before.json").read_text())
    registers = {}
    for servo_id, axis in zip(IDS, arm.ARM, strict=True):
        state = raw[axis]
        frame = bytearray(128)
        frame[5] = servo_id
        frame[55] = 1
        for reg, val in [(3, 777),(9,state["low"]),(11,state["high"]),
                         (31,state["homing_raw"]),(56,state["tick"])]:
            struct.pack_into("<H",frame,reg,val)
        registers[servo_id] = frame
    master, slave = pty.openpty()
    tty.setraw(slave)
    writes = []
    def serve():
        stream = b""
        injected = False
        try:
            while True:
                stream += os.read(master,1024)
                while len(stream) >= 4 and len(stream) >= stream[3] + 4:
                    n = stream[3] + 4
                    message, stream = stream[:n], stream[n:]
                    _, _, i, size, command, reg, *params = message
                    assert sum(message[2:]) % 256 == 255 and i in IDS
                    data = registers[i]
                    status = 0
                    if command == 2:
                        payload = data[reg:reg + params[0]]
                    elif command == 3:
                        assert reg in {55,31,9,11} and len(params[:-1]) == (1 if reg == 55 else 2)
                        assert data[40] == 0 and (reg == 55 or data[55] == 0)
                        writes.append((i,reg))
                        payload = b""
                        if fail and not injected and i == 3 and reg == 11:
                            status = 32
                            injected = True
                        else:
                            if reg == 31:
                                def signed(v):
                                    return 2048-v if v & 2048 else v
                                old = signed(struct.unpack_from("<H",data,31)[0])
                                new = signed(int.from_bytes(bytes(params[:-1]),"little"))
                                tick = struct.unpack_from("<H",data,56)[0]
                                struct.pack_into("<H",data,56,(tick + old - new) % 4096)
                            data[reg:reg + len(params)-1] = bytes(params[:-1])
                    else:
                        raise AssertionError(command)
                    reply = bytes([i,len(payload)+2,status])+payload
                    os.write(master,b"\xff\xff"+reply+bytes([(~sum(reply)) & 255]))
        except OSError:
            pass
    thread = threading.Thread(target=serve,daemon=True)
    thread.start()
    try:
        with tempfile.TemporaryDirectory() as temp:
            current = Path(temp) / "current.json"
            shutil.copy(here / "jetson-current-before.json", current)
            with serial.Serial(os.ttyname(slave),baudrate=1_000_000,timeout=0.05,
                               write_timeout=0.05,exclusive=True) as port:
                try:
                    observed, _, locks = restore(port,before,requested,current,request)
                except OSError:
                    assert fail and snapshot(arm._Bus(port))[0] == before
                    assert json.loads(current.read_text()) == before
                    print("PTY failure and verified rollback", len(writes), "writes")
                else:
                    assert not fail and observed == requested and list(locks.values()) == [1]*6
                    assert json.loads(current.read_text()) == requested
                    print("PTY success and file replacement", len(writes), "writes")
    finally:
        os.close(slave)
        os.close(master)

run()
run(fail=True)
