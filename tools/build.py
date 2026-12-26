"""Build the same Boot/A/B source list for GNU Arm and prepare the pinned Keil inputs."""

import argparse
import hashlib
import json
import os
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
os.chdir(ROOT)
SDK = Path("build/ci-deps/AT32/libraries")
DEV = SDK / "cmsis/cm4/device_support"
RT = Path("build/ci-deps/FreeRTOS-Kernel")
PORT = RT / "portable/GCC/ARM_CM4F"
GEN = Path("build/generated")
REGIONS = {"boot": (0x08000000, 12), "A": (0x08003000, 56), "B": (0x08011000, 56)}
INCLUDES = [
    Path("."),
    Path("src"),
    Path("ota"),
    GEN,
    DEV,
    DEV.parent / "core_support",
    SDK / "drivers/inc",
    RT / "include",
    PORT,
]
COMMON = ["AT32F402CBU7", "USE_STDPERIPH_DRIVER", "HEXT_VALUE=24000000", "NDEBUG"]


def revision():
    if os.getenv("GITHUB_SHA"):
        return os.environ["GITHUB_SHA"]
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return "0" * 40


def version():
    return int(re.search(r"FIRMWARE_VERSION (0x[0-9a-fA-F]+)", Path("src/link.h").read_text())[1], 16)


def output(p, content):
    if not p.exists() or p.read_bytes() != content.encode():
        p.write_bytes(content.encode())


def groups(slot):
    boot = slot == "boot"
    drivers = "crm gpio flash wdt" if boot else "crm gpio flash wdt pwc tmr spi dma exint scfg misc usart"
    group = {}
    if boot:
        group["Boot"] = [Path("ota/boot.c"), Path("ota/slots.c"), Path("src/protocol.c")]
    else:
        group["Application"] = [Path("main.c"), Path("src/bridge.h")]
        group["IMU"] = [
            Path("src") / x
            for x in ["imu.c", "tilt.c", "tilt.h", "calibration.c", "calibration.h", "parameters.c"]
        ]
        group["Motor"] = [
            Path("src/bus.c"),
            Path("src/query.h"),
            Path("src/drive.c"),
            Path("src/drive.h"),
        ]
        group["Serial"] = [
            Path("src") / x for x in ["host.c", "link.c", "protocol.c", "link.h", "protocol.h"]
        ]
        group["FreeRTOS"] = [
            Path("src/FreeRTOSConfig.h"),
            RT / "tasks.c",
            RT / "list.c",
            RT / "queue.c",
            PORT / "port.c",
        ]
    group["Device"] = [GEN / f"system_{slot}.c"] + [
        SDK / f"drivers/src/at32f402_405_{s}.c" for s in drivers.split()
    ]
    return group


def prepare():
    if not (DEV / "system_at32f402_405.c").is_file() or not (PORT / "port.c").is_file():
        import ci_deps

        ci_deps.main()
    GEN.mkdir(exist_ok=True, parents=True)
    output(GEN / "at32f402_405_conf.h", (DEV / "at32f402_405_conf_template.h").read_text())
    output(GEN / "revision.h", "#define BUILD_REV 0x" + revision()[:8] + "u\n")
    for slot, (org, kb) in REGIONS.items():
        system = (DEV / "system_at32f402_405.c").read_text()
        system = re.sub(
            r"(#define VECT_TAB_OFFSET\s+)0x0\b", lambda m: m[1] + hex(org - 0x8000000), system
        )
        if not re.search(r"#define VECT_TAB_OFFSET\s+" + hex(org - 0x8000000) + r"\b", system):
            raise ValueError("VTOR offset")
        output(GEN / f"system_{slot}.c", system)
        for env in ("gcc", "mdk"):
            v = (DEV / f"startup/{env}/startup_at32f402_405.s").read_text()
            if env == "mdk":
                v = v.replace("Stack_Size      EQU     0x00000400", "Stack_Size      EQU     0x00001000")
            # Reserved exception vector words 7..10 identify the actual linked image.
            words = iter(
                [0x4C42444D if slot == "boot" else 0x3142444D, version(), int(revision()[:8], 16), org]
            )
            v, n = re.subn(
                r"(?m)^([ \t]*(?:\.word|DCD)[ \t]+)0\b", lambda m: m[1] + hex(next(words)), v, count=4
            )
            if n != 4:
                raise ValueError("expected four reserved vector words")
            output(GEN / f"startup_{slot}_{env}.s", v)
        ld = (DEV / "startup/gcc/linker/AT32F402xB_FLASH.ld").read_text()
        ld = re.sub(r"(?m)^_estack\s*=.*?;", "_estack = 0x200117f0;", ld)
        ld = re.sub(r"(?m)^_Min_Heap_Size\s*=.*?;", "_Min_Heap_Size = 0;", ld)
        ld = re.sub(r"(?m)^_Min_Stack_Size\s*=.*?;", "_Min_Stack_Size = 0x1000;", ld)
        ld = re.sub(r"0x08000000, LENGTH = \d+K", f"0x{org:08x}, LENGTH = {kb}K", ld)
        ld = ld.replace("LENGTH = 70K", "LENGTH = 0x117f0").replace(
            ".init_array :", ".init_array (READONLY) :"
        )
        if "LENGTH = 0x117f0" not in ld or f"LENGTH = {kb}K" not in ld:
            raise ValueError("linker layout")
        output(GEN / f"{slot}.ld", ld)
        output(
            GEN / f"{slot}.sct",
            f"""LR_FLASH 0x{org:08x} 0x{kb * 1024:x} {{
  ER_FLASH 0x{org:08x} 0x{kb * 1024:x} {{
    *.o (RESET, +First)
    *(InRoot$$Sections)
    .ANY (+RO)
  }}
  RW_RAM 0x20000000 0x117f0 {{
    .ANY (+RW +ZI)
  }}
}}
""",
        )


def build(slot):
    out = Path("build") / slot
    out.mkdir(exist_ok=True)
    flags = "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -g2 -ffunction-sections -fdata-sections -fno-math-errno -ffp-contract=off".split()
    flags += (
        ["-Os" if slot == "boot" else "-O2"]
        + ["-D" + s for s in COMMON]
        + ["-I" + str(i) for i in INCLUDES]
    )
    flags += ["-DAPP_SLOT=" + hex(REGIONS[slot][0])]
    files = [GEN / f"startup_{slot}_gcc.s"] + [
        p for g in groups(slot).values() for p in g if p.suffix == ".c"
    ]

    def compile_one(src):
        obj = out / (src.name + ".o")
        opt = (
            ["-std=gnu11", "-Wall", "-Wextra", "-Werror"]
            if src.parent in [Path("."), Path("src"), Path("ota")]
            else []
        )
        subprocess.run(["arm-none-eabi-gcc", *flags, *opt, "-c", src, "-o", obj], check=True)
        return obj

    with ThreadPoolExecutor(6) as ex:
        objs = list(ex.map(compile_one, files))
    elf = out / "bridge.elf"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            *flags,
            "-nostartfiles",
            "--specs=nano.specs",
            "--specs=nosys.specs",
            f"-Wl,--gc-sections,-Map={out}/bridge.map",
            f"-T{GEN}/{slot}.ld",
            *objs,
            "-lm",
            "-o",
            elf,
        ],
        check=True,
    )
    subprocess.run(["arm-none-eabi-size", elf], check=True)
    subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", elf, out / "bridge.bin"], check=True)
    img = (out / "bridge.bin").read_bytes()
    (out / "bridge.bin").write_bytes(img + b"\xff" * (-len(img) % 4))
    checksum = hashlib.sha256((out / "bridge.bin").read_bytes()).hexdigest()
    output(out / "build.json", json.dumps({"revision": revision(), "sha256": checksum}) + "\n")
    print(slot, checksum)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("target", nargs="?", choices=["all", "prepare", *REGIONS], default="all")
    a = parser.parse_args()
    prepare()
    for slot in REGIONS:
        if a.target in ("all", slot):
            build(slot)
