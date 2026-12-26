"""Check what ships to the operator, including Intel HEX boundaries and OTA refusal paths."""

import hashlib
import io
import json
import struct
import sys
import subprocess
import zipfile
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import images as image_format
from build import REGIONS, groups


def check_gcc_inputs():
    for slot, (addr, kb) in REGIONS.items():
        where = Path("build") / slot
        sources = [x for files in groups(slot).values() for x in files if x.suffix == ".c"]
        link_map = (where / "bridge.map").read_text()
        for name in [f"startup_{slot}_gcc.s", *(p.name for p in sources)]:
            assert f"/{name}.o" in link_map, name
        image = (where / "bridge.bin").read_bytes()
        sp, pc = struct.unpack_from("<II", image)
        assert sp == 0x200117F0 and addr < (pc & ~1) < addr + kb * 1024
        elf = where / "bridge.elf"
        header = subprocess.check_output(["arm-none-eabi-objdump", "-h", elf], text=True)
        vectors = next(line.split() for line in header.splitlines() if ".isr_vector" in line)
        assert int(vectors[3], 16) == addr and int(vectors[4], 16) == addr
        symbols = subprocess.check_output(["arm-none-eabi-nm", elf], text=True)
        reset = next(line.split()[0] for line in symbols.splitlines() if line.endswith(" Reset_Handler"))
        assert pc == (int(reset, 16) | 1)
        addresses = {s[2]: int(s[0], 16) for line in symbols.splitlines() if len(s := line.split()) == 3}
        assert addresses["_ebss"] <= 0x20010000 < addresses["_msp_floor"] == sp - 4096
        if slot != "boot":
            assert addresses["retained"] == 0x20010000
            assert ".fault" in header and "CONTENTS" not in header.split(".fault", 1)[1].splitlines()[1]
            for index, name in [(3, "HardFault_Handler"), (16 + 59, "DMA2_Channel4_IRQHandler")]:
                handler = addresses[name]
                assert handler != addresses["Default_Handler"]
                assert struct.unpack_from("<I", image, 4 * index)[0] == (handler | 1)
    print("GNU Arm objects, ELF vectors, fault SRAM, MSP, reset entry and slot layout OK")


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
    check_gcc_inputs()
    meta = json.loads((path / "manifest.json").read_text())
    lines = (path / "SHA256SUMS").read_text().splitlines()
    assert "protocol.md" in {line.split("  ", 1)[1] for line in lines}
    for line in lines:
        checksum, name = line.split("  ", 1)
        assert name.isascii() and name == Path(name).name
        assert hashlib.sha256((path / name).read_bytes()).hexdigest() == checksum
    archive = path / f"MicroDuck-{meta['firmware']}-{meta['compiler']}.ota.zip"
    m, images = image_format.load_images(archive)
    assert m == meta
    image = verify_hex(path / "factory.hex")
    boot = image[: m["images"]["boot"]["size"]]
    image_format.validate_image(boot, 0x08000000, 12288, m["firmware"], m["revision"])
    assert hashlib.sha256(boot).hexdigest() == m["images"]["boot"]["sha256"]
    active = images["A"]
    assert image[0x3000 : 0x3000 + len(active)] == active
    assert set(image[0x3000 + len(active) : 0x1F000]) == {255} and set(image[0x1F000 + 36 :]) == {255}
    header = struct.unpack_from("<9I", image, 0x1F000)
    assert header == (
        image_format.BOARD,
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
            image_format.load_images(buf)
        except ValueError:
            return
        raise AssertionError("accepted " + mode)

    for case in ("digest", "board", "slot", "version", "revision", "extra"):
        bad_package(case)
    print(path, "factory HEX, OTA ZIP, identity, address, reserved pages and rejection checks OK")


if __name__ == "__main__":
    check(Path(sys.argv[1] if len(sys.argv) > 1 else "dist/gcc"))
