"""Rebuild all three µVision targets and verify a release with the same checks as CI."""

import os
import subprocess
import sys
from pathlib import Path


def main():
    root = Path(__file__).resolve().parent.parent
    os.chdir(root)
    uv = Path(os.environ.get("UV4", "C:/Keil/UV4/UV4.exe"))
    if not uv.is_file():
        raise SystemExit("Set UV4 to the installed UV4.exe path")
    subprocess.run([sys.executable, "tools/build.py", "prepare"], check=True)
    project = "Microduck_bridge_mcucode"
    si = subprocess.STARTUPINFO()
    si.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    si.wShowWindow = subprocess.SW_HIDE
    for name in (project, "SlotB", "Boot"):
        log = Path("build") / ("uv-" + name + ".log")
        proc = subprocess.run(
            [uv, "-r", project + ".uvprojx", "-t", name, "-j0", "-o", log],
            startupinfo=si,
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        text = log.read_text(errors="replace") if log.exists() else ""
        if proc.returncode != 0 or "0 Error(s), 0 Warning(s)" not in text:
            raise SystemExit(f"{name} failed with status {proc.returncode}: {text[-2500:]}")
        print(name, next((line for line in text.splitlines() if "Program Size:" in line), ""), flush=True)
    subprocess.run([sys.executable, "tools/package_ci.py", "keil"], check=True)
    subprocess.run([sys.executable, "tests/release_test.py", "dist/keil"], check=True)


if __name__ == "__main__":
    main()
