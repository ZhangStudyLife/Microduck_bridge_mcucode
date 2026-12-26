"""Check what ships to the operator, including Intel HEX boundaries and OTA refusal paths."""

import hashlib
import io
import json
import struct
import sys
import zipfile
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import xml.etree.ElementTree as ET

import bridge

from build import COMMON, REGIONS, groups


def check_keil_inputs():
    tree = ET.parse("Microduck_bridge_mcucode.uvprojx")
    slots = {"Microduck_bridge_mcucode": "A", "SlotB": "B", "Boot": "boot"}
    targets = tree.findall("Targets/Target")
    assert {t.findtext("TargetName") for t in targets} == set(slots)
    for t in targets:
        slot = slots[t.findtext("TargetName")]
        files = [
            p.text.replace(chr(92), "/").removeprefix("./")
            for g in t.findall("Groups/Group")
            if g.findtext("GroupOption/CommonProperty/IncludeInBuild") != "0"
            for p in g.findall(".//FilePath")
        ]
        expected = {x.as_posix() for paths in groups(slot).values() for x in paths if x.suffix == ".c"}
        actual = {x for x in files if x.endswith(".c")}
        assert expected == actual, (slot, expected ^ actual)
        assert f"build/generated/startup_{slot}_mdk.s" in files
        keys = t.findtext(".//Cads/VariousControls/Define").split(",")
        assert set(keys) == set(COMMON + [f"APP_SLOT={hex(REGIONS[slot][0])}"])
        assert t.findtext(".//LDads/ScatterFile").replace(chr(92), "/").endswith(f"/{slot}.sct")
    print("Keil/GCC source lists, defines, startup and slot mapping OK")


def verify_hex(path):
    combined = bytearray()
    page = None
    done = False
    for ln in path.read_text().splitlines():
        assert ln.startswith(":") and not done
        raw = bytes.fromhex(ln[1:])
        n, offset, typ = struct.unpack_from(">BHB", raw)
        assert len(raw) == n + 5 and sum(raw) % 256 == 0
        data = raw[4:-1]
        if typ == 4:
            page = int.from_bytes(data, "big") << 16
        elif typ == 0:
            assert page + offset == 0x08000000 + len(combined)
            combined += data
        elif typ == 1:
            assert not n
            done = True
        else:
            raise AssertionError(typ)
    assert done and len(combined) == 0x1F800
    return combined


def check(path):
    check_keil_inputs()
    meta = json.loads((path / "manifest.json").read_text())
    for line in (path / "SHA256SUMS").read_text().splitlines():
        checksum, name = line.split("  ", 1)
        assert hashlib.sha256((path / name).read_bytes()).hexdigest() == checksum
    archive = path / f"MicroDuck-{meta['firmware']}-{meta['compiler']}.ota.zip"
    m, images = bridge.load_images(archive)
    assert m == meta
    image = verify_hex(path / "factory.hex")
    boot = image[: m["images"]["boot"]["size"]]
    bridge.validate_image(boot, 0x08000000, 12288, m["firmware"], m["revision"])
    assert hashlib.sha256(boot).hexdigest() == m["images"]["boot"]["sha256"]
    active = images["A"]
    assert image[0x3000 : 0x3000 + len(active)] == active
    assert set(image[0x3000 + len(active) : 0x1F000]) == {255} and set(image[0x1F000 + 36 :]) == {255}
    header = struct.unpack_from("<9I", image, 0x1F000)
    assert header == (
        bridge.BOARD,
        0x8003000,
        len(active),
        zlib.crc32(active),
        1,
        zlib.crc32(image[0x1F000:0x1F014]),
        0x900D1042,
        0x75A81E01,
        0xC011F18A,
    )

    def bad_package(mode):
        buf = io.BytesIO()
        contents = dict(images)
        m = json.loads(json.dumps(meta))
        if mode == "digest":
            contents["A"] = active[:-1] + bytes([active[-1] ^ 1])
        elif mode == "board":
            m["board"] = "MDB2"
        elif mode == "slot":
            contents["A"] = images["B"]
            m["images"]["A"].update(size=len(images["B"]), sha256=m["images"]["B"]["sha256"])
        elif mode == "version":
            m["firmware"] = "v99.0.0"
        elif mode == "revision":
            m["revision"] = "a" * 40 if m["revision"][:8] != "aaaaaaaa" else "b" * 40
        elif mode == "extra":
            contents["boot"] = boot
        with zipfile.ZipFile(buf, "w") as z:
            z.writestr("manifest.json", json.dumps(m))
            for k, v in contents.items():
                z.writestr(k + ".bin", v)
        buf.seek(0)
        try:
            bridge.load_images(buf)
        except ValueError:
            return
        raise AssertionError("accepted " + mode)

    for case in ("digest", "board", "slot", "version", "revision", "extra"):
        bad_package(case)
    print(path, "factory HEX, OTA ZIP, identity, address, reserved pages and rejection checks OK")


if __name__ == "__main__":
    check(Path(sys.argv[1] if len(sys.argv) > 1 else "dist/gcc"))
