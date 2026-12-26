"""Run the shipping Linux installer against the bootloader C frame parser + NOR model."""

import ctypes as c
import json
import struct
import sys
from pathlib import Path

from release_test import verify_hex

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from images import BOARD, load_images
from reference import Link, frame

lib = c.CDLL("./build/boot_peer.so")
lib.boot_byte.argtypes = (c.c_uint8, c.c_uint32, c.c_void_p)
lib.load_factory.argtypes = (c.c_char_p, c.c_uint)
factory = bytes(verify_hex(Path("dist/gcc/factory.hex")))
lib.load_factory(factory, len(factory))
meta, images = load_images(
    Path("dist/gcc")
    / ("MicroDuck-" + json.loads(Path("dist/gcc/manifest.json").read_text())["firmware"] + "-gcc.ota.zip")
)


class Port:
    def __init__(self):
        self.clock = 0xFFFFF000
        self.buf = bytearray()
        self.lost = set()

    @property
    def in_waiting(self):
        return len(self.buf)

    def read(self, n):
        if not self.buf:
            raise TimeoutError("simulated lost reply")
        out = self.buf[:n]
        del self.buf[:n]
        return bytes(out)

    def reset_input_buffer(self):
        self.buf.clear()

    def write(self, data):
        assert self.baudrate == 115200
        out = c.create_string_buffer(36)
        seq = struct.unpack_from("<I", data, 4)[0]
        kind = data[8]
        off = struct.unpack_from("<I", data, 9)[0] if kind == 3 else 0
        fault = kind, off
        drop = fault not in self.lost and fault in {(1, 0), (2, 0), (3, 128), (3, 256), (4, 0), (5, 0)}
        if drop:
            self.lost.add(fault)
            if fault == (3, 256):
                data = data[:-1] + bytes([data[-1] ^ 0x80])  # Corrupt one request before the write.
        for b in data:
            self.clock += 694
            if lib.boot_byte(b, self.clock, out):
                assert out.raw == frame(0x21, seq, out.raw[8:-2])
                if not drop:
                    self.buf.extend(out.raw)
        return len(data)


port = Port()
link = Link(port)
A, B = 0x08003000, 0x08011000
assert lib.choose(0) == A
for address, gen in [(B, 2), (A, 3)]:
    assert link.install(images) == (address, gen)
    assert lib.choose(0) == address
    assert lib.choose(address) == address
    assert lib.choose(0) == address
assert len(port.lost) == 6
assert link.rescue()[:3] == (BOARD, A, 3)
print("Linux to C bootloader: A -> B -> A, corrupted data, dropped ACKs, generation and headers OK")
