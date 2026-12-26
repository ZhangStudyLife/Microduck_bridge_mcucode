"""Shared host-side image and archive checks for the GCC release."""

import hashlib
import json
import struct
import zipfile

BOARD = 0x3142444D
SLOTS = {0x08003000: "A", 0x08011000: "B"}


def validate_image(data, base, capacity, version=None, revision=None):
    if not 512 <= len(data) <= capacity or len(data) % 4:
        raise ValueError("invalid size")
    sp, pc = struct.unpack_from("<II", data)
    if (
        not 0x20000000 < sp <= 0x200117F0
        or sp % 8
        or not pc & 1
        or not base + 256 <= pc < base + len(data)
    ):
        raise ValueError("invalid MSP or reset address")
    marker, fw, rev, linked = struct.unpack_from("<4sIII", data, 28)
    if marker != (b"MDBL" if base == 0x08000000 else b"MDB1") or linked != base:
        raise ValueError("wrong board or slot")
    if version and version != f"v{fw >> 16}.{(fw >> 8) & 255}.{fw & 255}":
        raise ValueError("firmware version mismatch")
    if revision and revision[:8] != f"{rev:08x}":
        raise ValueError("image was built from a different revision")


def load_images(path):
    with zipfile.ZipFile(path) as z:
        if sorted(z.namelist()) != ["A.bin", "B.bin", "manifest.json"] or any(
            i.file_size > 57344 for i in z.infolist()
        ):
            raise ValueError("unexpected OTA contents")
        m = json.loads(z.read("manifest.json"))
        if m["board"] != "MDB1" or m["format"] != 1 or len(m["revision"]) != 40 or not m["firmware"]:
            raise ValueError("wrong board or OTA format")
        images = {}
        for base, name in SLOTS.items():
            raw = z.read(name + ".bin")
            h = m["images"][name]
            if (
                h["base"] != base
                or h["size"] != len(raw)
                or hashlib.sha256(raw).hexdigest() != h["sha256"]
            ):
                raise ValueError("invalid image digest or address")
            validate_image(raw, base, 57344, m["firmware"], m["revision"])
            images[name] = raw
        return m, images
