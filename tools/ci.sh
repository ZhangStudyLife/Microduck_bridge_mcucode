#!/usr/bin/env bash
set -euo pipefail
ulimit -c 0
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 PYTHONUTF8=1
mkdir -p build
if [[ "${1:-}" != --cached ]]; then
    python3 tools/ci_deps.py
fi
python3 tools/build.py prepare
cflags=(-std=c11 -O2 -Wall -Wextra -Werror -Isrc -Ibuild/generated)
gcc "${cflags[@]}" tests/link_unit.c src/protocol.c src/link.c -o build/link_unit
./build/link_unit
gcc "${cflags[@]}" tests/rx.c -o build/rx_test
./build/rx_test
gcc "${cflags[@]}" -shared -fPIC tests/link_peer.c src/protocol.c src/link.c -o build/link_peer.so
python3 tests/serial_pty.py
python3 tests/telemetry.py
gcc "${cflags[@]}" tests/drive.c src/drive.c src/protocol.c -lm -o build/drive_test
./build/drive_test
gcc "${cflags[@]}" -DIMU_TEST -Iota tests/attitude.c src/tilt.c src/calibration.c src/parameters.c src/protocol.c -lm -o build/attitude
./build/attitude
python3 tools/build.py
gcc "${cflags[@]}" ota/slots.c ota/test_ab.c src/protocol.c -o build/test_ab
./build/test_ab
python3 tools/package_ci.py
python3 tests/release_test.py
gcc "${cflags[@]}" -shared -fPIC -DSERIAL_TEST ota/test_ab.c ota/slots.c src/protocol.c -o build/boot_peer.so
python3 tests/upgrade.py
