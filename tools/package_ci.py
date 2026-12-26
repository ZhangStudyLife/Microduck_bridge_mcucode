"""Produce a first-install HEX and a separate, interchangeable Boot-compatible OTA ZIP."""

import hashlib
import json
import os
import struct
import subprocess
import sys
import zipfile
import zlib
from pathlib import Path

from bridge import BOARD, validate_image

from build import REGIONS, revision, version


def sha(data):
    return hashlib.sha256(data).hexdigest()


def record(addr, kind, data):
    body = struct.pack(">BHB", len(data), addr, kind) + data
    return ":" + (body + bytes([-sum(body) & 255])).hex().upper()


def factory_hex(data):
    lines = []
    for start in range(0, len(data), 65536):
        lines.append(record(0, 4, struct.pack(">H", 0x800 + (start >> 16))))
        for a in range(start, min(start + 65536, len(data)), 16):
            lines.append(record(a & 65535, 0, data[a : a + 16]))
    lines.append(record(0, 1, b""))
    return ("\n".join(lines) + "\n").encode()


def main():
    tool = sys.argv[1] if len(sys.argv) > 1 else "gcc"
    if tool not in ["gcc", "keil"]:
        raise ValueError(tool)
    ver = version()
    tag = f"v{ver >> 16}.{(ver >> 8) & 255}.{ver & 255}"
    if os.getenv("GITHUB_REF_TYPE") == "tag" and os.getenv("GITHUB_REF_NAME") != tag:
        raise ValueError("tag must match " + tag)
    manifest = dict(board="MDB1", format=1, firmware=tag, compiler=tool, revision=revision(), images={})
    contents = {}
    dest = Path("dist") / tool
    dest.mkdir(exist_ok=True, parents=True)
    if tool == "keil":
        fromelf = os.getenv("FROMELF", "C:/Keil/ARM/ARMCLANG/bin/fromelf.exe")
    for k, (base, kb) in REGIONS.items():
        if tool == "keil":
            img = dest / (k + ".bin")
            subprocess.run(
                [fromelf, "--bin", "--output", img, Path("objects") / k / "bridge.axf"], check=True
            )
        else:
            img = Path("build") / k / "bridge.bin"
        data = img.read_bytes()
        data += b"\xff" * (-len(data) % 4)
        validate_image(data, base, kb * 1024, tag, revision())
        if tool == "gcc" and json.loads(img.with_name("build.json").read_text())["sha256"] != sha(data):
            raise ValueError("rebuild " + k)
        manifest["images"][k] = dict(
            base=base, size=len(data), free=kb * 1024 - len(data), sha256=sha(data)
        )
        contents[k + ".bin"] = data
    # Full provisioning writes boot + confirmed slot A. Last two parameter pages are not in this file.
    combined = bytearray(b"\xff" * 0x1F800)
    for name in ["boot", "A"]:
        offset = REGIONS[name][0] - 0x08000000
        raw = contents[name + ".bin"]
        combined[offset : offset + len(raw)] = raw
    meta = struct.pack("<5I", BOARD, REGIONS["A"][0], len(raw), zlib.crc32(raw), 1)
    meta += struct.pack("<4I", zlib.crc32(meta), 0x900D1042, 0x75A81E01, 0xC011F18A)
    combined[0x1F000 : 0x1F000 + len(meta)] = meta
    (dest / "factory.hex").write_bytes(factory_hex(combined))
    (dest / "manifest.json").write_bytes((json.dumps(manifest, indent=2) + "\n").encode())
    # Boot is never sent by the serial installer.
    archive = dest / f"MicroDuck-{tag}-{tool}.ota.zip"
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as z:
        for n in ("manifest.json", "A.bin", "B.bin"):
            entry = zipfile.ZipInfo(n)
            entry.create_system = 3
            data = (dest / n).read_bytes() if n == "manifest.json" else contents[n]
            z.writestr(entry, data, compress_type=zipfile.ZIP_DEFLATED)
    notice = dest / "NOTICE.txt"
    sections = [
        "MicroDuck Bridge MDB1 " + revision(),
        "Tilt and calibration: https://github.com/ZhangStudyLife/AT32F405_IMU (e6c3a05).\n"
        "See src/calibration.c for the author notice, upstream and changes. GPL-3.0-or-later applies to that module.",
        "Artery AT32 driver and SDK\nCopyright (c) 2025-2026 Artery Technology",
        Path("build/ci-deps/AT32/LICENSE.md").read_text(encoding="utf-8"),
        "FreeRTOS Kernel V11.3.3\nCopyright (C) 2021 Amazon.com, Inc. or its affiliates. All Rights Reserved.\n"
        "Copyright 2026 Arm Limited and/or its affiliates.",
        Path("build/ci-deps/FreeRTOS-Kernel/LICENSE.md").read_text(encoding="utf-8"),
        "CMSIS Cortex-M4 core support\nCopyright (c) 2009-2020 Arm Limited. All rights reserved.",
        Path("docs/licenses/Apache-2.0.txt").read_text(encoding="utf-8"),
        Path("docs/licenses/GPL-3.0.txt").read_text(encoding="utf-8"),
    ]
    notice.write_bytes(("\n\n".join(sections) + "\n").encode())
    files = [archive, dest / "factory.hex", dest / "manifest.json", notice]
    for name in ["tools/bridge.py", "tools/bench_s288.py", "tools/99-microduck-bridge.rules", "docs/串口协议.md", "docs/瑞莎联调.md"]:
        target = dest / Path(name).name
        target.write_bytes(Path(name).read_bytes())
        files.append(target)
    (dest / "SHA256SUMS").write_text("".join(f"{sha(f.read_bytes())}  {f.name}\n" for f in files))
    print(archive, manifest)


if __name__ == "__main__":
    main()
