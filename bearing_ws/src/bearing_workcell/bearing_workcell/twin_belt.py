"""Optional conveyor indicator. Standard library only, no ROS or Modbus client."""
from contextlib import contextmanager
from ipaddress import IPv4Address
import socket
import struct
from threading import Event, Thread
from time import time_ns


_PACKET = struct.Struct('!4sQB')  # magic, Unix nanoseconds, register 1
STATES = ('IDLE', 'MOVING', 'FAULT', 'DONE')


def endpoint(address):
    host, port = address.split(':')
    ip = IPv4Address(host)
    if (not ip.is_private or ip.is_unspecified or ip.is_multicast or ip.is_reserved
            or not port.isdecimal() or not 1024 <= int(port) <= 65535):
        raise ValueError('Expected a private IPv4 address and an unprivileged UDP port')
    return str(ip), int(port)


def decode(data):
    if len(data) != _PACKET.size:
        raise ValueError('Wrong conveyor packet size')
    magic, stamp, state = _PACKET.unpack(data)
    if magic != b'CV01' or state >= len(STATES):
        raise ValueError('Unknown conveyor packet')
    return stamp, STATES[state]


@contextmanager
def belt_stream(registers, destination=None):
    """Observe the enum only. A Modbus read would alter the controller watchdog."""
    if destination is None:
        yield
        return
    target = endpoint(destination)
    done = Event()

    def send():
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.setblocking(False)
                while not done.is_set():
                    data = _PACKET.pack(b'CV01', time_ns(), int(registers.state))
                    try:
                        sock.sendto(data, target)
                    except OSError:
                        pass  # lossy display, no retry or acknowledgement
                    done.wait(.05)
        except OSError:
            return  # No viewer network must not affect the conveyor controller.

    worker = Thread(target=send, daemon=True, name='conveyor-status')
    worker.start()
    try:
        yield
    finally:
        done.set()
        worker.join(timeout=.1)
