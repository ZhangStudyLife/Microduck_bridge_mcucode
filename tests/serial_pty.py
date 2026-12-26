"""Real pyserial on Linux PTY with C firmware at the other end (UART speed emulated)."""

import ctypes as c
import fcntl
import os
import pty
import select
import struct
import sys
import threading
import time
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from reference import RATES, Link, frame

from build import version

v = version()

lib = c.CDLL("./build/link_peer.so")
lib.transact.argtypes = [c.c_uint32, c.c_uint32, c.c_char_p, c.c_uint, c.c_void_p]
lib.transact.restype = c.c_uint
master, slave = pty.openpty()
stop = threading.Event()
missing = {}
faults = []


def now():
    return int(time.monotonic() * 1e6) & 0xFFFFFFFF


def peer():
    try:
        dst = c.create_string_buffer(192)
        while not stop.is_set():
            if not select.select([master], [], [], 0.005)[0]:
                continue
            data = os.read(master, 256)
            termios2 = fcntl.ioctl(slave, 0x802C542A, bytes(44))
            baud = struct.unpack_from("=I", termios2, 40)[0]
            n = lib.transact(now(), baud, data, len(data), dst)
            if not n:
                continue
            kind = dst.raw[2]
            if missing.get(kind, 0):
                missing[kind] -= 1
                continue
            # Noise, a different sequence, then a split correct reply.
            os.write(master, b"\x00\xfe" + frame(kind, 0, b"bad") + dst.raw[:7])
            time.sleep(0.001)
            os.write(master, dst.raw[7:n])
    except Exception as e:
        faults.append(e)


thread = threading.Thread(target=peer, daemon=True)
with serial.Serial(os.ttyname(slave), 115200, timeout=0.005, write_timeout=0.2, exclusive=True) as port:
    try:
        thread.start()
        link = Link(port)
        lib.init_peer(115200)
        info = link.discover()
        assert (
            info["baud"] == 115200
            and info["firmware"] == f"{v >> 16}.{v >> 8 & 255}.{v & 255}"
            and info["slot"] == "A"
            and not info["imu_valid"]
        )
        for baud in RATES:
            assert link.control()["rate_hz"] == 100
            info = link.change_baud(baud, info)
            assert info["baud"] == baud and info["phase"] == 0
        missing[7] = 3
        info = link.change_baud(3000000, info)
        assert info["baud"] == 3000000
        missing[5] = 1
        try:
            link.change_baud(2000000, info)
            raise AssertionError("lost prepare ACK must roll back")
        except RuntimeError:
            pass
        assert link.discover()["baud"] == 3000000
        sample = link.latest((1, 0, 0, 0), timeout=0.10)
        assert sample["body"]["projected_gravity"] == [0, 0, -1] and sample["age_at_tx_us"] == 420
        assert sample["roundtrip_us"] > 0
        assert not faults
        print(
            "Linux PTY: slowest scan, IMU offline discovery, 8 rates, lost prepare/commit, noisy split replies OK"
        )
    finally:
        stop.set()
        thread.join(timeout=1)
        os.close(master)
        os.close(slave)
if faults:
    raise faults[0]
