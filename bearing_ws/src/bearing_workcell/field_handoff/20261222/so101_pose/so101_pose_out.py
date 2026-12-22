"""Show the arm in Gazebo: pass on joint ticks that STSBus.read_pos has already read.

Adds no servo traffic, never blocks and never raises, so the motion stays the same with or without it.
"""
import json
import os
import socket
import time

CENTRAL = (os.environ.get("SO101_POSE_HOST", "192.168.55.100"), 5101)   # central RPi5, USB link
IDS = (1, 2, 3, 4, 5, 6)


class PoseOut:
    def __init__(self, address=CENTRAL):
        self.address, self.seen, self.sock = address, {}, None

    def add(self, sid, tick):
        try:
            now = time.monotonic()
            self.seen[sid] = (now, tick)
            rows = [self.seen.get(i, (0.0, None)) for i in IDS]
            if any(t is None or now - at > 0.4 for at, t in rows):
                return                      # wait until all six were read just now
            self.seen.clear()
            if self.sock is None:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.sock.setblocking(False)
            self.sock.sendto(json.dumps([int(t) for _, t in rows]).encode(), self.address)
        except Exception:
            pass                            # the picture may stop, the arm must not


pose_out = PoseOut()
