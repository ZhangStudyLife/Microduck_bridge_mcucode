"""Optional offline benchmark, no downloads. Requires NumPy, SciPy and host GCC."""

import argparse
import os
import subprocess
from pathlib import Path

import numpy as np
from scipy.interpolate import interp1d
from scipy.io import loadmat
from scipy.spatial.transform import Rotation as R

ROOT = Path(__file__).resolve().parents[1]
EXE = ROOT / "build" / ("replay.exe" if os.name == "nt" else "replay")


def compile_runner():
    EXE.parent.mkdir(exist_ok=True)
    subprocess.run(
        [
            "gcc",
            "-std=c11",
            "-O2",
            "-ffp-contract=off",
            "-Isrc",
            "tests/replay.c",
            "src/tilt.c",
            "-lm",
            "-o",
            EXE,
        ],
        cwd=ROOT,
        check=True,
    )


def estimate(x, adaptive=False):
    out = subprocess.run(
        [EXE, str(int(adaptive))],
        input=np.asarray(x, dtype="<f4").tobytes(),
        stdout=subprocess.PIPE,
        check=True,
    )
    return np.frombuffer(out.stdout, "<f4").reshape(len(x), 4).astype(float)


def vertical(q):
    return R.from_quat(q[:, [1, 2, 3, 0]]).inv().apply([0, 0, 1])


def score(estimate_z, reference_z):
    reference_z = reference_z / np.linalg.norm(reference_z, axis=1)[:, None]
    dot = np.einsum("ij,ij->i", estimate_z, reference_z)
    err = np.degrees(np.arccos(np.clip(dot, -1, 1)))
    return dict(
        samples=len(err), rmse_deg=float(np.sqrt(np.mean(err**2))), p95_deg=float(np.percentile(err, 95))
    )


def grandtour(imu, ref, shift=-0.004, adaptive=False):
    # Fixed nominal transform for the two ANYmal D traces only. Independent of the duck's mount.
    t = imu[:, 0] - imu[0, 0]
    t_ref = ref[:, 0] - imu[0, 0]
    z = R.from_quat(ref[:, 4:8]).inv().apply([0, 0, 1]) * [-1, -1, 1]
    ts = np.arange(0, t[-1], 0.001)
    data = np.c_[np.rad2deg(imu[:, 1:4]), imu[:, 4:7] / 9.80665]
    q = estimate(np.column_stack([np.interp(ts, t, c) for c in data.T]), adaptive)
    ground = interp1d(t_ref, z, axis=0)
    for rate in (50, 100):
        i = (ts > 8) & (ts < t_ref[-1] - 1) & (np.arange(len(ts)) % (1000 // rate) == 0)
        print(rate, score(vertical(q[i]), ground(ts[i] + shift)))


def broad(path, adaptive=False):
    data = loadmat(path, simplify_cells=True)
    ref = data["opt_quat"]
    good = data["movement"].astype(bool) & np.isfinite(ref).all(1) & (np.linalg.norm(ref, axis=1) > 0.5)
    raw = np.c_[np.rad2deg(data["imu_gyr"]), data["imu_acc"] / 9.80665]
    t = np.arange(len(raw)) * 1000 / data["sampling_rate"]
    ms = np.arange(int(np.ceil(t[-1])) + 1)
    q = estimate(np.column_stack([np.interp(ms, t, c) for c in raw.T]), adaptive)
    idx = t[good].astype(int)
    a = q[idx]
    b = q[np.minimum(idx + 1, len(q) - 1)]
    b[(a * b).sum(1) < 0] *= -1
    return score(vertical(a + (b - a) * (t[good] - idx)[:, None]), vertical(ref[good]))


def reem_trace(t, gyr, acc, reference, adaptive=False):
    # Dataset already puts Qualisys and IMUs on the same clock. Do not tune the lag on test runs.
    t = t - t[0]
    ms = np.rint(t * 1000).astype(int)
    assert np.all(np.diff(ms) == 10)
    data = np.c_[np.rad2deg(gyr), acc / 9.80665]
    q = estimate(np.column_stack([np.interp(np.arange(ms[-1] + 1), ms, c) for c in data.T]), adaptive)
    rows = {}
    for rate in (50, 100):
        selected = (ms > 8000) & (ms < ms[-1] - 1000) & (ms % (1000 // rate) == 0)
        rows[rate] = score(vertical(q[ms[selected]]), vertical(reference[selected]))
    return rows


def reem(path, adaptive=False):
    import h5py

    with h5py.File(path, "r") as h:
        d = h["data"]
        i = list(d.attrs["listIMUIDs"]).index("Pelvis")

        def channel(key, n):
            return d[key][:, i * n : (i + 1) * n]

        return reem_trace(
            d["time"][:], channel("gyr_i", 3), channel("acc_i", 3), channel("quat_ni", 4), adaptive
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--adaptive", action="store_true")
    sub = parser.add_subparsers(dest="dataset", required=True)
    sub.add_parser("reem").add_argument("directory", type=Path)
    sub.add_parser("broad").add_argument("directory", type=Path)
    anymal = sub.add_parser("grandtour")
    anymal.add_argument("directory", type=Path)
    anymal.add_argument("--reference-shift-ms", type=float, default=-4)
    opt = parser.parse_args()
    compile_runner()
    if opt.dataset == "reem":
        files = sorted(opt.directory.glob("ROBOT_*.h5"))
        if not files:
            parser.error("expected ROBOT_*.h5")
        for file in files:
            print(file.name, reem(file, opt.adaptive))
    elif opt.dataset == "broad":
        rows = []
        for f in sorted(opt.directory.glob("*.mat")):
            result = broad(f, opt.adaptive)
            print(f.name, result)
            rows.append(result["rmse_deg"])
        if not rows:
            parser.error("expected BROAD data_mat/*.mat")
        print(len(rows), "equal-weight mean RMSE, degrees", np.mean(rows))
    else:

        def read(name, n):
            return np.loadtxt(opt.directory / name, delimiter=",", skiprows=1, usecols=range(n))

        grandtour(
            read("sensor_data.csv", 7),
            read("groundtruth.csv", 8),
            opt.reference_shift_ms / 1000,
            opt.adaptive,
        )


if __name__ == "__main__":
    main()
