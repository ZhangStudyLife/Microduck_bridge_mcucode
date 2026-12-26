"""Unloaded S288 bench. Requires an exact endpoint list and explicit power/motion flags."""

import argparse
import gc
import fcntl
import struct
import csv
import json
import math
import time
from pathlib import Path
import serial
from bridge import Link, KP_SCALE, KD_SCALE, target


def key(j):
    return j["bus"], j["id"]


def identify(g, expected):
    live = {key(j): j for j in g["joints"]}
    if set(live) != set(expected) or not g["enabled"]:
        raise RuntimeError(f"unexpected topology {list(live)}")
    for j in live.values():
        if not j["fresh"] or j["warning"] or j["fault"] or j["timeout"] or not 9 <= j["volts"] <= 13:
            raise RuntimeError(f"bad feedback {j}")
    return [live[e] for e in expected]


def endpoint(s):
    bus, index = map(int, s.split(":"))
    if not 1 <= bus <= 3 or not 0 <= index < 15:
        raise ValueError(s)
    return bus, index


def cycle(name, t, amplitude):
    if name == "turn":  # two raised-cosine moves with equal dwell times
        phase = (t - 0.35) / (3.5 * amplitude / 360 + 0.65)
        half = int(phase)
        u = phase - half
        span = 3.5 * amplitude / 360
        w = min(1, u * (span + 0.65) / span)
        if phase <= 0:
            return 0.0, 0.0
        sign = (-1) ** half
        angle = (1 - sign * math.cos(math.pi * w)) * amplitude / 2
        velocity = sign * amplitude * math.pi * math.sin(math.pi * w) / (2 * span)
        return angle, velocity
    if name == "sine":
        if 0 < t < 8:
            return amplitude * math.sin(math.tau * t), amplitude * math.tau * math.cos(math.tau * t)
    return 0.0, 0.0


def rx_counters(port):
    data = struct.unpack("20i", fcntl.ioctl(port.fileno(), 0x545D, bytes(80)))
    return dict(
        zip(("rx", "tx", "framing", "overruns", "parity", "breaks", "buffer_overruns"), data[4:11])
    )


def run(board, opts, rows, metrics):
    axes = opts.axes
    previous_gc = gc.isenabled()
    gc.collect()
    start = board.control()
    if start["motor_active"]:
        raise RuntimeError("already active")
    try:
        initial = identify(board.start_drive(60), axes)
        for k in range(40):
            initial = identify(board.drive([]), axes)
            time.sleep(0.002)
        if any(abs(j["velocity_rad_s"]) > 0.12 for j in initial):
            raise RuntimeError("not stationary")
        metrics["initial"] = initial
        p0 = [j["position_rad"] for j in initial]
        last = [j["out_deg"] for j in initial]
        unwrapped = [0.0] * len(axes)
        print("origin", [(key(j), j["out_deg"]) for j in initial], flush=True)
        before = board.control()
        gc.disable()
        counters = rx_counters(board.port)
        gap0, stream0, crc0 = board.imu_gaps, board.imu_count, board.bad
        tick = round(1e9 / opts.hz)
        skips = 0
        if opts.profile == "step":
            plan = [(0.0, 0.40)]
            for _ in range(opts.cycles):
                plan.extend([(opts.degrees, 0.50), (0.0, 0.50), (-opts.degrees, 0.50), (0.0, 0.50)])
        elif opts.profile == "turn":
            plan = [(0.0, 0.4 + 2 * (3.5 * opts.turns + 0.65) + 0.4)]
        else:
            plan = [(0.0, 8.50)]
        start_ns = due = time.perf_counter_ns()
        for phase, (angle, secs) in enumerate(plan):
            for k in range(round(secs * opts.hz)):
                remaining = due - time.perf_counter_ns()
                if remaining > 0:
                    time.sleep(remaining / 1e9)
                now = time.perf_counter_ns()
                if now - due >= tick:
                    missed = (now - due) // tick
                    skips += missed
                    due += missed * tick
                due += tick
                t = (now - start_ns) / 1e9
                speed = 0.0
                if opts.profile in ("turn", "sine"):
                    angle, speed = cycle(
                        opts.profile,
                        min(t, secs - 0.45),
                        360 * opts.turns if opts.profile == "turn" else opts.degrees,
                    )
                # Look-ahead is only meaningful when the complete reference is known.
                desired = angle
                if opts.lead_ms and opts.profile in ("turn", "sine"):
                    desired, speed = cycle(
                        opts.profile,
                        min(t + opts.lead_ms * 1e-3, secs - 0.45),
                        360 * opts.turns if opts.profile == "turn" else opts.degrees,
                    )
                goals = []
                for i, (b, m) in enumerate(axes):
                    if opts.profile != "zero":
                        goals.append(
                            target(
                                b,
                                m,
                                p0[i] + math.radians(desired * (-1) ** i),
                                opts.kp / KP_SCALE,
                                opts.kd / KD_SCALE,
                                velocity_rad_s=math.radians(speed * (-1) ** i)
                                if opts.feedforward
                                else 0.0,
                            )
                        )
                r = board.drive(goals, imu=opts.imu)
                joints = identify(r, axes)
                imu = r.get("imu") if opts.imu else board.latest(timeout=0.016) if opts.separate else None
                sample_end = time.perf_counter_ns()
                for i, j in enumerate(joints):
                    diff = (j["out_deg"] - last[i] + 180) % 360 - 180
                    unwrapped[i] += diff
                    last[i] = j["out_deg"]
                    rotor = math.degrees(j["position_rad"] - p0[i])
                    ref = angle * (-1) ** i
                    if (
                        abs(diff) > 25
                        or abs(rotor - ref) > 20
                        or abs(unwrapped[i] - rotor) > 18
                        or abs(j["velocity_rad_s"]) > 7.5
                    ):
                        raise RuntimeError(
                            f"unexpected travel {j['id']} ref={ref} rotor={rotor} output={unwrapped[i]}"
                        )
                    rows.append(
                        (
                            phase,
                            k,
                            j["bus"],
                            j["id"],
                            ref,
                            rotor,
                            unwrapped[i],
                            j["out_deg"],
                            j["velocity_rad_s"],
                            j["volts"],
                            r["sequence"],
                            r["host_send_ns"] - start_ns,
                            r["host_receive_ns"] - start_ns,
                            r["accept_us"],
                            r["send_us"],
                            r["time_us"],
                            r["queue_us"],
                            r["bus_us"],
                            r["roundtrip_us"],
                            (sample_end - r["host_send_ns"]) // 1000,
                            imu["age_upper_us"] if imu else "",
                            imu["sample"] if imu else "",
                            int(r["receipt_retried"]),
                            desired * (-1) ** i,
                            speed * (-1) ** i if opts.feedforward else 0.0,
                        )
                    )
        metrics.update(
            skipped_periods=skips,
            receipt_reads=board.receipt_reads,
            uart_delta={k: v - counters[k] for k, v in rx_counters(board.port).items()},
            imu_frames=board.imu_count - stream0,
            imu_gaps=board.imu_gaps - gap0,
            crc_errors=board.bad - crc0,
            board_before=before,
        )
        board.drive([])
        metrics.update(bus=board.buses(), board_after=board.control())
    finally:
        if previous_gc:
            gc.enable()
        board.stop_drive()
    metrics["final"] = board.motors()
    print(
        "power",
        metrics["final"]["enabled"],
        "rows",
        len(rows),
        "periods skipped",
        metrics["skipped_periods"],
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=3000000)
    parser.add_argument("--axes", nargs="+", required=True, type=endpoint)
    parser.add_argument("--profile", choices=["zero", "step", "turn", "sine"], default="zero")
    parser.add_argument("--enable-power", action="store_true", required=True)
    parser.add_argument("--allow-motion", action="store_true")
    view = parser.add_mutually_exclusive_group()
    view.add_argument("--imu", action="store_true", help="combined S288 and IMU receipt")
    view.add_argument("--separate", action="store_true", help="use separate IMU transactions")
    parser.add_argument(
        "--feedforward", action="store_true", help="include the analytic turn or sine velocity"
    )
    parser.add_argument("--hz", type=int, choices=[50, 100, 200, 400, 500], default=100)
    parser.add_argument("--kp", type=int, default=45, help="wire gain, not SI")
    parser.add_argument("--kd", type=int, default=132, help="wire gain, not SI")
    parser.add_argument("--lead-ms", type=float, default=0, help="planned trajectories only, 0..12 ms")
    parser.add_argument("--turns", type=int, choices=range(1, 4), default=1)
    parser.add_argument("--cycles", type=int, choices=range(1, 11), default=3)
    parser.add_argument("--degrees", type=float, default=8.0)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if len(set(args.axes)) != len(args.axes) or len(args.axes) > 15:
        parser.error("check axes")
    if not (0 <= args.lead_ms <= 12) or (args.lead_ms and args.profile not in ("sine", "turn")):
        parser.error("lead is only for planned smooth trajectories")
    if args.profile != "zero" and not args.allow_motion:
        parser.error("moving test requires --allow-motion")
    if not (0 < args.degrees <= 12 and 1 <= args.kp <= 60 and 1 <= args.kd <= 200):
        parser.error("bench limits")
    if args.profile == "step" and math.radians(args.degrees) * args.kp / KP_SCALE > 0.46:
        parser.error("reduce amplitude or Kp")
    csvpath = args.out.with_suffix(".csv")
    details = args.out.with_suffix(".json")
    if csvpath.exists() or details.exists():
        parser.error("choose a new output name")
    metrics = {"args": vars(args), "completed": False}
    rows = []
    with csvpath.open("x", newline="") as f, details.open("x") as meta:
        writer = csv.writer(f)
        writer.writerow(
            "phase k bus id ref_deg rotor_deg output_deg absolute_deg velocity_rad_s voltage sequence host_tx_ns host_rx_ns board_rx_us board_tx_us board_end_us queue_us bus_us rtt_us loop_us imu_age_upper_us imu_sample receipt_retried commanded_deg commanded_deg_s".split()
        )
        try:
            with serial.Serial(
                args.port, args.baud, timeout=0.001, write_timeout=0.1, exclusive=True
            ) as port:
                board = Link(port)
                metrics["identity"] = board.discover(args.baud)
                run(board, args, rows, metrics)
                metrics["completed"] = True
        finally:
            writer.writerows(rows)
            json.dump(metrics, meta, default=str, indent=2)


if __name__ == "__main__":
    main()
