"""Packet fixtures for the Linux reader, including ID 14 and unsigned wraparound."""

import math
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from reference import BOARD, Link
from reference import target as s288_target
from reference import (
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

assert (
    s288_target(1, 10, 0.81, 0.98, 0.025, velocity_rad_s=2.0, torque_nm=0.04).hex()
    == "1a2400eb002e9612000f002600"
)
assert (
    s288_target(3, 10, -1.61, 1.95, 0.01, velocity_rad_s=-1.74, torque_nm=-0.07).hex()
    == "3ac2ff34ff610edbff1e000f00"
)
for key in ((0, 1, 0), (1, 15, 0), (1, 1, float("nan"))):
    try:
        s288_target(*key, 1.0, 0.0)
    except ValueError:
        continue
    raise AssertionError("invalid axis or position")


# A drive receipt can be re-read after a lost response. The target must be sent once.
class ReceiptPeer:
    baudrate = 3000000

    def __init__(self):
        self.types = []
        self.data = bytearray()

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, n):
        if not self.data:
            raise TimeoutError("lost")
        answer = self.data[:n]
        del self.data[:n]
        return answer

    def write(self, packet):
        op = packet[2]
        self.types.append(op)
        n = int.from_bytes(packet[4:8], "little")
        if op == 0x44:
            assert struct.unpack_from("<II", packet, 8) == (BOARD, 42)
            header = struct.pack("<BIIIBB", 0, 0xFFFFFFE0, 0xFFFFFFF0, 186, 1, 15)
            nodes = b"".join(
                struct.pack("<BBBHhi", 16 + i, 1, 24, 3000 + i, -2, -50000 - i) for i in range(15)
            )
            sensor = struct.pack(
                "<IBB10fII", 130, 3 if n == 1 else 0, 10, 1, 0, 0, 0, 180, 0, 0, 0, 0, 1, 99, 56
            )
            self.data.extend(frame(0x43, n, header + nodes + sensor))
            assert len(self.data) == 244
        return len(packet)


peer = ReceiptPeer()
client = Link(peer)
client.owner = 42
client.origin_us = 0xFFFFFFF0
client.command_seq = 0
for i in (1, 2):
    state = client.drive([s288_target(1, 10, 0, 0, 0)], imu=True, mount=(1, 0, 0, 0))
    assert state["receipt_retried"] and state["queue_us"] == 16 and state["bus_us"] == 202
    assert len(state["joints"]) == 15 and state["joints"][10]["rotor_raw"] == -50010
    if i == 1:
        assert state["imu"]["body"]["projected_gravity"] == [0, 0, -1]
    else:
        assert state["imu"] is None and state["imu_error"]
assert peer.types == [0x42, 0x44, 0x42, 0x44] and client.receipt_reads == 2
print("combined 15-motor + IMU ACK, uint32 clock wrap and read-only receipt retry passed")

from reference import stop_detail

assert "bus 1 ID 10" in stop_detail(
    5, [dict(bus=1, id=10, shell=50, winding=28, voltage=11.5, error=0, warning=0)]
)
assert "500 ms" in stop_detail(17, [])
