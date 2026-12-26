"""Packet fixtures for the Linux reader, including ID 14 and unsigned wraparound."""

import math
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from bridge import (
    body_observation,
    decode_group,
    decode_motors,
    frame,
    mounting_rotation,
    observation,
)

payload = bytearray(struct.pack("<IBB", 0xFFFFFFFF, 1, 15))
for i in range(15):
    payload += struct.pack("<BBBHhi", (1 + i // 5) * 16 + i, int(i != 6), 24, 5000 + i, -50, -1500000 - i)
p = frame(0x34, 123, payload)
assert len(p) == 181
v = decode_group(p[8:-2])
assert v["time_us"] == 0xFFFFFFFF and v["enabled"] and len(v["joints"]) == 15
assert v["joints"][6] == dict(bus=2, id=6, fresh=False)
assert v["joints"][14]["out_deg"] == 5014 * 360 / 8192 and v["joints"][14]["rotor_raw"] == -1500014
for broken in [
    payload[:-1],
    payload[:6] + bytes([0x1F]) + payload[7:],
    payload[:17] + payload[6:17] + payload[28:],
]:
    try:
        decode_group(broken)
    except ValueError:
        continue
    raise AssertionError("bad joint packet accepted")
sample = bytes.fromhex("fcee102c23170100000062c917000000000040050000ce952d31")
for more in (True, False):
    body = bytes([1, 0, 0, 1 | (128 if more else 0)]) + struct.pack("<BBII26s", 1, 0, 10, 0, sample)
    v = decode_motors(body)
    assert v["more"] == more and v["cached"][0]["voltage"] == 11.5
print("15-way telemetry, stale flags, paging, bad ID, bad length, duplicate key OK")


# Upstream velocity policy begins with angular velocity (rad/s) and gravity in trunk frame.
payload = struct.pack("<IBB10f", 0xFFFFFFFF, 3, 10, 1, 0, 0, 0, 180, 0, 0, 0, 0, 1)
a = observation(payload)
assert a["time_us"] == 0xFFFFFFFF and a["gravity"] == [0, 0, -1]
assert math.isclose(a["gyro_rad_s"][0], math.pi)
mount = [0.5**0.5, 0, 0.5**0.5, 0]  # trunk = (+z,+y,-x)
b = body_observation(a, mount)
assert math.isclose(b["base_ang_vel"][2], -math.pi)
assert math.isclose(b["projected_gravity"][0], -1)
for bad in (
    payload[:-1],
    payload[:4] + b"\x00" + payload[5:],
    payload[:6] + struct.pack("<f", math.nan) + payload[10:],
):
    try:
        observation(bad)
    except ValueError:
        continue
    raise AssertionError("invalid IMU accepted")
for mount in ([0] * 4, [1, 1, 0, 0], [math.nan] * 4):
    try:
        body_observation(a, mount)
    except ValueError:
        continue
    raise AssertionError("invalid mounting")
print("observation: rad/s, projected gravity, mounting convention and invalid samples OK")

# Recover all 24 proper axis-aligned installations, including the half-turn cases.
from itertools import product

inv_sqrt = 0.5**0.5
targets = []
for sign in product((-1, 1), repeat=3):
    targets.append([0.5] + [0.5 * s for s in sign])
for i in range(4):
    target = [0.0, 0.0, 0.0, 0.0]
    target[i] = 1.0
    targets.append(target)
    for j in range(i + 1, 4):
        for sign in (-1, 1):
            target = [0.0, 0.0, 0.0, 0.0]
            target[i] = inv_sqrt
            target[j] = sign * inv_sqrt
            targets.append(target)
assert len(targets) == 24
for q in targets:
    inv = [q[0], -q[1], -q[2], -q[3]]
    pose = body_observation({"gyro_rad_s": [0, 0, -1], "gravity": [-0.5, 0, -math.sqrt(0.75)]}, inv)
    mount = mounting_rotation(pose["base_ang_vel"], pose["projected_gravity"])
    assert abs(abs(sum(x * y for x, y in zip(mount, q))) - 1) < 1e-8
try:
    mounting_rotation([0, 0, -1], [0, 0, -1])
except ValueError:
    pass
else:
    raise AssertionError("unobservable mounting accepted")
print("two-pose mounting: 24 orientations and degenerate input OK")
