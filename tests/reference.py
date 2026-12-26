"""Independent PC test peer for the MCU parser, A/B simulation and test vectors."""

import binascii
import math
import secrets
import struct
import sys
import time
import zlib
from images import BOARD, SLOTS, validate_image

RATES = (3000000, 2000000, 1000000, 6000000, 4000000, 921600, 460800, 115200)


def observation(payload):
    if len(payload) != 46 or payload[5] != 10:
        raise ValueError("expected wxyz + filtered six axes")
    stamp, flags, _, w, x, y, z, gx, gy, gz, ax, ay, az = struct.unpack("<IBB10f", payload)
    norm = w * w + x * x + y * y + z * z
    if not flags & 1 or not 0.96 < norm < 1.04 or not all(map(math.isfinite, (gx, gy, gz, ax, ay, az))):
        raise ValueError("invalid IMU sample")
    # IMU frame. Apply the actual installation transform once on the Linux side.
    return dict(
        time_us=stamp,
        calibrated=bool(flags & 2),
        gyro_rad_s=[math.radians(a) for a in (gx, gy, gz)],
        gravity=[2 * (w * y - x * z) / norm, -2 * (w * x + y * z) / norm, 2 * (x * x + y * y) / norm - 1],
        accel_g=[ax, ay, az],
        quaternion=[w, x, y, z],
    )


def body_observation(sample, mount):
    """Rotate both policy inputs once. mount is the measured sensor-to-body wxyz rotation."""
    if len(mount) != 4 or not 0.999 <= sum(x * x for x in mount) <= 1.001:
        raise ValueError("provide unit sensor-to-body quaternion (w,x,y,z)")
    norm = math.sqrt(sum(x * x for x in mount))
    w, x, y, z = (x / norm for x in mount)

    def rotate(v):
        a, b, c = v
        dx, dy, dz = 2 * (y * c - z * b), 2 * (z * a - x * c), 2 * (x * b - y * a)
        return [a + w * dx + y * dz - z * dy, b + w * dy + z * dx - x * dz, c + w * dz + x * dy - y * dx]

    return dict(base_ang_vel=rotate(sample["gyro_rad_s"]), projected_gravity=rotate(sample["gravity"]))


def mounting_rotation(level, nose_up):
    """Two static gravity vectors in sensor coordinates. Body axes are forward, left, up."""

    def unit(v):
        norm = math.hypot(*v)
        if not 0.95 < norm < 1.05:
            raise ValueError("use projected unit gravity from 'sample' in the sensor frame")
        return [a / norm for a in v]

    down, tilted = unit(level), unit(nose_up)
    z = [-a for a in down]
    height = sum(a * b for a, b in zip(tilted, z))
    forward = [height * b - a for a, b in zip(tilted, z)]
    length = math.hypot(*forward)
    if length < 0.35 or height > 0.001:
        raise ValueError("second pose must raise the nose by 21 to 90 degrees without roll")
    x = [a / length for a in forward]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    # The largest diagonal of 4*q*q^T remains well conditioned at a 180 degree mounting.
    outer = [
        [1 + x[0] + y[1] + z[2], z[1] - y[2], x[2] - z[0], y[0] - x[1]],
        [z[1] - y[2], 1 + x[0] - y[1] - z[2], x[1] + y[0], x[2] + z[0]],
        [x[2] - z[0], x[1] + y[0], 1 - x[0] + y[1] - z[2], y[2] + z[1]],
        [y[0] - x[1], x[2] + z[0], y[2] + z[1], 1 - x[0] - y[1] + z[2]],
    ]
    index = max(range(4), key=lambda i: outer[i][i])
    return [v / (2 * math.sqrt(outer[index][index])) for v in outer[index]]


RATIO = 70070.0 / 243.0
COUNTS_PER_RAD = RATIO * 32768 / math.tau
SPEED_PER_RAD_S = RATIO * 2.56 / math.tau
KP_SCALE = 1280000 / (RATIO**2)
KD_SCALE = 100 * KP_SCALE
DRIVE_ERRORS = {
    1: "wire format",
    2: "no active drive session",
    3: "stale feedback or sequence",
    4: "invalid previous feedback",
    5: "PD demand above limit",
    6: "previous command pending",
    7: "session stopped",
    8: "missing motor response",
}


def stop_detail(code, motors):
    """Explain the MCU cutoff using the cached fault frame, even with power now off."""
    reason = {
        0: "none",
        1: "timeout or stalled motor task",
        2: "stop request",
        5: "motor limit, warning or error",
        8: "no supported topology",
        15: "unexpected motor mode or timeout",
        16: "motor task quarantined",
        17: "no fresh drive command for 500 ms",
    }.get(code, "unknown stop")
    limits = []
    if code == 5:
        for j in motors:
            prefix = f"bus {j['bus']} ID {j['id']}"
            if j["shell"] >= 50:
                limits.append(f"{prefix}: shell {j['shell']} C >= 50 C")
            if j["winding"] >= 55:
                limits.append(f"{prefix}: winding {j['winding']} C >= 55 C")
            if not 9 <= j["voltage"] <= 13:
                limits.append(f"{prefix}: voltage {j['voltage']} V outside 9..13 V")
            if j["error"] or j["warning"]:
                limits.append(f"{prefix}: error {j['error']}, warning {j['warning']}")
    return ", ".join(limits) if limits else reason


def target(bus, motor_id, position_rad, kp, kd, *, velocity_rad_s=0.0, torque_nm=0.0):
    """One S288 command in output-equivalent SI units. Position uses the multi-turn rotor."""
    if bus not in (1, 2, 3) or motor_id not in range(15):
        raise ValueError("invalid bus or ID")
    if not all(map(math.isfinite, (position_rad, kp, kd, velocity_rad_s, torque_nm))) or min(kp, kd) < 0:
        raise ValueError("invalid S288 values")
    values = (
        round(torque_nm * 256000 / RATIO),
        round(velocity_rad_s * SPEED_PER_RAD_S),
        round(position_rad * COUNTS_PER_RAD),
        round(kp * KP_SCALE),
        round(kd * KD_SCALE),
    )
    if (kp and not values[3]) or (kd and not values[4]):
        raise ValueError("gain rounds to zero")
    try:
        return struct.pack("<Bhhihh", bus * 16 + motor_id, *values)
    except struct.error as exc:
        raise ValueError("S288 wire range exceeded") from exc


def frame(kind, seq, payload):
    v = struct.pack("<BBI", kind, len(payload), seq & 0xFFFFFFFF) + payload
    return b"\xa5\x5a" + v + struct.pack("<H", binascii.crc_hqx(v, 65535))


class Link:
    def __init__(self, port):
        self.port = port
        self.buf = bytearray()
        self.seq = 0
        self.bad = 0
        self.imu_count = 0
        self.imu_gaps = 0
        self.imu_seq = None
        self.last_imu = None
        self.owner = 0
        self.receipt_reads = 0
        self.synced = False

    def read(self, limit):
        while time.monotonic() < limit:
            while len(self.buf) >= 4:
                if self.buf[:2] != b"\xa5\x5a" or self.buf[3] > (234 if self.buf[2] == 0x43 else 180):
                    del self.buf[0]
                    continue
                n = self.buf[3] + 10
                if len(self.buf) < n:
                    break
                v = self.buf[:n]
                if binascii.crc_hqx(v[2:-2], 65535) != int.from_bytes(v[-2:], "little"):
                    self.bad += 1
                    del self.buf[0]
                    continue
                del self.buf[:n]
                seq = int.from_bytes(v[4:8], "little")
                payload = v[8:-2]
                if v[2] == 1 and len(payload) == 46 and payload[5] == 10:
                    if self.imu_seq is not None:
                        gap = (seq - self.imu_seq - 1) & 0xFFFFFFFF
                        if gap < 0x80000000:
                            self.imu_gaps += gap
                    self.imu_seq = seq
                    self.imu_count += 1
                    self.last_imu = bytes(payload)
                return v[2], seq, payload
            self.buf += self.port.read(max(1, min(4096, self.port.in_waiting)))
        raise TimeoutError("no response")

    def send(self, kind, payload):
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        data = frame(kind, self.seq, payload)
        if self.port.write(data) != len(data):
            raise IOError("short write")

    def switch(self, rate):
        # On the Zero 3W, going directly from 3 Mbaud to 4 Mbaud can pick
        # 62.526 MHz. Preselect the fractional clock without transmitting.
        if sys.platform.startswith("linux") and rate == 4000000:
            self.port.baudrate = 921600
        self.imu_seq = self.last_imu = None
        self.port.baudrate = rate
        self.synced = False
        self.buf.clear()
        self.port.reset_input_buffer()

    def boot(self, payload):
        self.send(0x20, payload)
        stop = time.monotonic() + 1
        while True:
            kind, seq, data = self.read(stop)
            if kind == 0x21 and seq == self.seq:
                break
        if len(data) != 26 or data[:2] != bytes([payload[0], 0]):
            raise ValueError("boot NACK " + data.hex())
        return struct.unpack_from("<6I", data, 2)

    def exchange(self, kind, seq, body, timeout=0.12):
        return self.exchange_type(kind, kind + 1, seq, body, timeout)

    def exchange_type(self, kind, expected, seq, body, timeout=0.12):
        packet = frame(kind, seq, body)
        if self.port.write(packet) != len(packet):
            raise IOError("short write")
        end = time.monotonic() + timeout
        while True:
            tag, rxseq, payload = self.read(end)
            if tag == expected and rxseq == seq:
                return payload

    def hello(self):
        nonce = secrets.randbits(32) or 1
        p = self.exchange(2, nonce, struct.pack("<I", BOARD))
        if len(p) < 48 or len(p) % 4:
            raise ValueError("invalid identification length")
        model, wire, fw, rev, baud, phase, stamp, slot, generation, confirmed, flags, n, *rates = (
            struct.unpack("<%dI" % (len(p) // 4), p)
        )
        if (
            model != BOARD
            or wire >> 16 != 1
            or n != len(rates)
            or baud != self.port.baudrate
            or baud not in rates
        ):
            raise ValueError("unexpected identification")
        self.token = nonce
        self.seq = stamp
        return dict(
            board="MDB1",
            protocol=f"{wire >> 16}.{wire & 65535}",
            firmware=f"{fw >> 16}.{(fw >> 8) & 255}.{fw & 255}",
            revision=f"{rev:08x}",
            baud=baud,
            phase=phase,
            time_us=stamp,
            slot=SLOTS.get(slot, "standalone"),
            generation=generation,
            confirmed=confirmed == 0xC011F18A,
            imu_valid=bool(flags & 1),
            servo_power=bool(flags & 2),
            fault=bool(flags & 4),
            imu_error=(flags >> 8) & 255,
            disabled_buses=(flags >> 16) & 7,
            supported=rates,
        )

    def discover(self, preferred=None):
        order = list(dict.fromkeys(([preferred] if preferred else []) + list(RATES)))
        # Rescan after the trial window to recover a host restart during switching.
        unsupported = set()
        for attempt in range(2):
            for baud in order:
                if baud in unsupported:
                    continue
                try:
                    self.switch(baud)
                except (OSError, ValueError):
                    unsupported.add(baud)
                    continue
                time.sleep(0.012)
                for _ in range(2):
                    try:
                        reply = self.hello()
                        if reply["phase"] == 0:
                            return reply
                    except (TimeoutError, ValueError):
                        pass
                self.buf.clear()
        raise TimeoutError(
            f"no stable MDB1 application on {self.port.port}, tried {order}, unsupported {sorted(unsupported)}"
        )

    def change_baud(self, baud, info):
        if baud not in info["supported"]:
            raise ValueError("unsupported rate")
        # Control commands consume a HELLO nonce and even an unused one expires after 500 ms.
        # Always start PREPARE with an independent, fresh handshake.
        info = self.hello()
        if info["servo_power"]:
            raise ValueError("disable servo power before switching")
        if baud == info["baud"]:
            return info
        old = info["baud"]
        try:
            request = secrets.randbits(32) or 1
            data = self.exchange(4, request, struct.pack("<III", BOARD, baud, self.token))
            if data != struct.pack("<III", BOARD, baud, 0):
                raise ValueError("change rejected")
            time.sleep(0.065)
            self.switch(baud)
            for _ in range(3):
                try:
                    ack = self.exchange(6, request, struct.pack("<II", BOARD, baud))
                    if ack != struct.pack("<III", BOARD, baud, 0):
                        raise ValueError("commit rejected")
                    break
                except TimeoutError:
                    pass
        except (OSError, ValueError):
            # The board might have received PREPARE or COMMIT even if the ACK was lost.
            pass
        actual = self.discover(baud)
        if actual["baud"] != baud:
            raise RuntimeError(f"rate not committed, detected {actual['baud']} (previously {old})")
        return actual

    def latest(self, mount=None, timeout=0.010):
        """One request per policy tick. Never serve a cache after an IMU error."""
        nonce = secrets.randbits(32) or 1
        start = time.perf_counter_ns()
        raw = self.exchange(0x3A, nonce, struct.pack("<I", BOARD), timeout)
        elapsed = (time.perf_counter_ns() - start) // 1000
        return self.decode_sample(raw, elapsed, timeout, mount)

    @staticmethod
    def decode_sample(raw, elapsed, timeout, mount=None):
        if len(raw) != 54:
            raise ValueError("bad observation packet")
        seq, age = struct.unpack_from("<II", raw, 46)
        if elapsed > timeout * 1000000 or age > 2500:
            raise TimeoutError("late IMU sample")
        s = observation(raw[:46])
        s.update(sample=seq, age_at_tx_us=age, roundtrip_us=elapsed, age_upper_us=elapsed + age)
        if mount is not None:
            s["body"] = body_observation(s, mount)
        return s

    def control(self, op=0, arg=0):
        self.hello()
        seq = secrets.randbits(32) or 1
        raw = self.exchange(0x38, seq, struct.pack("<IBBHI", BOARD, op, arg, 0, self.token), 0.35)
        names = "board op result rate_hz samples missed overruns dma_error stalls imu_error valid gyro_calibrated fault uptime_us busy_permil min_us max_us peak_latency_cycles peak_compute_cycles tx_dropped uart_error crc_error uart_restart motor_active buses_disabled cal_state poses cal_error clock_hz external stack_imu stack_motor stack_host tilt_adaptive".split()
        if len(raw) != 4 * len(names):
            raise ValueError("status length")
        info = dict(zip(names, struct.unpack("<%dI" % len(names), raw)))
        if info["board"] != BOARD or info["op"] != op or info["result"]:
            raise ValueError(str(info))
        if op == 10:
            self.owner = seq
        elif op in (2, 3, 6):
            self.owner = 0
        return info

    def drive(self, targets, timeout=0.024, *, imu=False, mount=None):
        """Replace all active targets. Empty or omitted endpoints get the zero-torque packet."""
        if not self.owner:
            raise RuntimeError("call start_drive first")
        if (
            len(targets) > 15
            or any(len(t) != 13 for t in targets)
            or len(set(t[0] for t in targets)) != len(targets)
        ):
            raise ValueError("invalid/duplicate target list")
        self.command_seq = (self.command_seq + 1) & 0xFFFFFFFF or 1
        body = struct.pack("<IIIB", BOARD, self.owner, self.origin_us, len(targets)) + b"".join(targets)
        begin = time.perf_counter_ns()
        kind = 0x42 if imu else 0x40
        retry = False
        # A command is transmitted exactly once. A lost response may be queried
        # by sequence and session only. Never extend the board's motion lease.
        window = min(timeout, 0.0035 + (len(body) + 70 + 11 * len(targets)) * 10 / self.port.baudrate)
        try:
            response = self.exchange(kind, self.command_seq, body, window)
        except TimeoutError:
            remaining = timeout - (time.perf_counter_ns() - begin) * 1e-9
            if remaining < 0.001:
                raise
            self.receipt_reads += 1
            retry = True
            self.buf.clear()
            response = self.exchange_type(
                0x44, kind + 1, self.command_seq, struct.pack("<II", BOARD, self.owner), remaining
            )
        end = time.perf_counter_ns()
        if end - begin > timeout * 1e9:
            raise TimeoutError("late motor response")
        if len(response) < 9:
            raise ValueError("short drive ACK")
        status, accepted, sent = struct.unpack_from("<BII", response)
        if status:
            message = DRIVE_ERRORS.get(status, "unknown error")
            if status in (2, 7):
                last = self.motors()
                if last["stop"]:
                    message += ", " + last["stop_reason"]
            raise RuntimeError(f"S288 command rejected ({status}): " + message)
        state = decode_group(response[9:-54] if imu else response[9:])
        if imu:
            try:
                state["imu"] = self.decode_sample(response[-54:], (end - begin) // 1000, timeout, mount)
            except (TimeoutError, ValueError) as error:
                state["imu"] = None
                state["imu_error"] = str(error)
        if not state["enabled"]:
            raise RuntimeError("servo power off")
        self.origin_us = state["time_us"]
        fresh = {
            j["bus"] * 16 + j["id"]
            for j in state["joints"]
            if j["fresh"] and not (j["fault"] or j["warning"] or j["timeout"])
        }
        if any(t[0] not in fresh for t in targets):
            raise RuntimeError("invalid addressed motor")
        state.update(
            sequence=self.command_seq,
            receipt_retried=retry,
            accept_us=accepted,
            send_us=sent,
            queue_us=(sent - accepted) & 0xFFFFFFFF,
            bus_us=(self.origin_us - sent) & 0xFFFFFFFF,
            roundtrip_us=(end - begin) // 1000,
            host_send_ns=begin,
            host_receive_ns=end,
        )
        return state

    def rescue(self, seconds=6):
        """Catch even a watchdog loop. INFO alone cannot erase or program anything."""
        self.switch(115200)
        nonce = secrets.randbits(32) or 1
        stop = time.monotonic() + seconds
        # Keep a single sequence: on a populated board CRC verification may exceed a probe period.
        while time.monotonic() < stop:
            try:
                data = self.exchange(0x20, nonce, b"\x01", 0.045)
            except TimeoutError:
                continue
            if len(data) == 26 and data[:2] == b"\x01\0":
                state = struct.unpack_from("<6I", data, 2)
                if state[0] != BOARD:
                    raise ValueError("different bootloader")
                self.seq = nonce
                return state
        raise TimeoutError("no MDB1 bootloader at 115200")

    def install(self, images):
        board, active, gen, offset, addr, cap = self.rescue()
        if (
            board != BOARD
            or (active and active not in SLOTS)
            or addr not in SLOTS
            or addr == active
            or cap != 57344
        ):
            raise ValueError("board/slot")
        buf = images[SLOTS[addr]]
        validate_image(buf, addr, cap)
        print("candidate", SLOTS[addr], len(buf), "previous generation", gen)
        begin = struct.pack("<BIIII", 2, BOARD, addr, len(buf), zlib.crc32(buf))
        try:
            self.boot(begin)
        except TimeoutError:
            # No data has been sent yet; BEGIN only erases the inactive metadata.
            self.boot(begin)
        for off in range(0, len(buf), 128):
            block = buf[off : off + 128]
            chunk = struct.pack("<BI", 3, off) + block
            try:
                cursor = self.boot(chunk)[3]
            except TimeoutError:
                # An ACK may have been lost. Never program a word twice.
                state = self.boot(b"\x01")
                if state[:3] != (BOARD, active, gen) or state[4] != addr:
                    raise RuntimeError("target restarted during update")
                cursor = state[3]
                if cursor == off:
                    cursor = self.boot(chunk)[3]
            if cursor != off + len(block):
                raise ValueError("wrong write offset")
            if not (cursor % 4096) or cursor == len(buf):
                print(f"uploaded {cursor}/{len(buf)}", flush=True)
        try:
            self.boot(b"\x04")
        except TimeoutError:
            # A lost END reply is harmless only if reset actually starts our candidate.
            pass
        try:
            self.boot(b"\x05")
        except TimeoutError:
            pass  # finish_install still requires a matching, confirmed image.
        return addr, gen + 1


def decode_group(p):
    if len(p) < 6 or p[5] > 15 or len(p) != 6 + p[5] * 11:
        raise ValueError("invalid joint telemetry")
    entries = []
    seen = set()
    for addr, flags, voltage, pos, speed, rotor in struct.iter_unpack("<BBBHhi", p[6:]):
        bus = addr >> 4
        id = addr & 15
        if not 1 <= bus <= 3 or id == 15 or addr in seen or pos > 8191:
            raise ValueError("joint address/range")
        seen.add(addr)
        joint = dict(bus=bus, id=id, fresh=bool(flags & 1))
        if joint["fresh"]:
            joint.update(
                timeout=bool(flags & 2),
                fault=bool(flags & 4),
                warning=bool(flags & 8),
                volts=voltage * 0.5,
                out_deg=pos * 360 / 8192,
                speed_raw=speed,
                rotor_raw=rotor,
                position_rad=rotor / COUNTS_PER_RAD,
                velocity_rad_s=speed / SPEED_PER_RAD_S,
            )
        entries.append(joint)
    return dict(time_us=int.from_bytes(p[:4], "little"), enabled=bool(p[4]), joints=entries)


def decode_motors(raw):
    if len(raw) < 4 or raw[0] != 1 or len(raw) != 4 + 36 * (raw[3] & 127) or (raw[3] & 127) > 4:
        raise ValueError("invalid snapshot")
    out = dict(enabled=bool(raw[1]), stop=raw[2], more=bool(raw[3] & 128), cached=[])
    for i in range(raw[3] & 127):
        bus, id, ok, loss, v = struct.unpack_from("<BBII26s", raw, 4 + 36 * i)
        crc = 0xFFFFFFFF
        for (w,) in struct.iter_unpack("<I", v[2:22]):
            crc ^= w
            for j in range(32):
                crc = ((crc << 1) ^ (0x04C11DB7 if crc >> 31 else 0)) & 0xFFFFFFFF
        if v[:2] != b"\xfc\xee" or id >= 15 or v[2] & 15 != id or crc != int.from_bytes(v[22:], "little"):
            raise ValueError("invalid S288 feedback")
        shell, winding, volts, m, speed, rotor, err, axis = struct.unpack_from("<bBBhhiIH", v, 3)
        out["cached"].append(
            dict(
                bus=bus,
                id=id,
                ok=ok,
                loss=loss,
                deg=(axis & 8191) * 360 / 8192,
                rotor=rotor,
                voltage=volts / 2,
                shell=shell,
                winding=winding,
                error=err,
                warning=axis >> 13,
                timeout=v[2] >> 7,
            )
        )
    return out
