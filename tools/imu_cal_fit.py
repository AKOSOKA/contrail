#!/usr/bin/env python3
"""Offline 6-position accelerometer fit (RocketLoggerV2.md section 3.4, step 4).

Cross-checks the on-device fit done by the calibration firmware, or fits data you
captured some other way. Input is the CSV printed by the calibration firmware's
`dump` command:

    sensor,face,ax,ay,az
    lsm6dso32,+X,0.998123,0.004512,-0.011020
    ...

Usage:
    python3 tools/imu_cal_fit.py dump.csv
    python3 tools/imu_cal_fit.py dump.csv --sensor adxl375 --tol 0.05

Solves calibrated = M @ raw + b (12 unknowns) with numpy.linalg.lstsq and prints the
result plus the per-face check, in the same form as the firmware's `show` output.
"""
import argparse
import csv
import json
import sys

import numpy as np

FACES = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0),
         "-Y": (0, -1, 0), "+Z": (0, 0, 1), "-Z": (0, 0, -1)}
DEFAULT_TOL = {"lsm6dso32": 0.01, "adxl375": 0.05}


def load(path):
    data = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            face = row["face"].strip().upper()
            if face not in FACES:
                sys.exit(f"unknown face {row['face']!r}")
            data.setdefault(row["sensor"].strip().lower(), {})[face] = [
                float(row["ax"]), float(row["ay"]), float(row["az"])]
    return data


def fit(faces):
    names = sorted(faces)
    raw = np.array([faces[n] for n in names])
    truth = np.array([FACES[n] for n in names], dtype=float)
    A = np.hstack([raw, np.ones((len(names), 1))])
    X, *_ = np.linalg.lstsq(A, truth, rcond=None)   # (4, 3): rows = raw x,y,z,1
    M, b = X[:3].T, X[3]
    return names, raw, truth, M, b


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--sensor", help="only fit this sensor (lsm6dso32 or adxl375)")
    ap.add_argument("--tol", type=float, help="pass tolerance in g (default 0.01 LSM, 0.05 ADXL)")
    args = ap.parse_args()

    data = load(args.csv)
    ok_all = True
    out = {}
    for sensor, faces in data.items():
        if args.sensor and sensor != args.sensor.lower():
            continue
        if len(faces) < 6:
            print(f"{sensor}: only {len(faces)} faces, need all 6 ({', '.join(sorted(faces))})")
            ok_all = False
            continue
        names, raw, truth, M, b = fit(faces)
        cal = raw @ M.T + b
        err = np.abs(cal - truth).max(axis=1)
        mag = np.linalg.norm(cal, axis=1)
        tol = args.tol or DEFAULT_TOL.get(sensor, 0.01)
        ok = bool(err.max() < tol)
        ok_all &= ok
        print(f"\n{sensor}: calibrated = M @ raw + b")
        for i in range(3):
            print(f"  [{M[i,0]:+.5f} {M[i,1]:+.5f} {M[i,2]:+.5f}] * raw + {b[i]:+.5f}")
        for n, c, e, m in zip(names, cal, err, mag):
            print(f"  {n} up: cal [{c[0]:+.4f} {c[1]:+.4f} {c[2]:+.4f}]  |a|={m:.4f}  max err {e:.4f} g")
        print(f"  rms |a| error {np.sqrt(np.mean((mag - 1) ** 2)):.4f} g, worst {err.max():.4f} g "
              f"-> {'PASS' if ok else 'FAIL'} (tol {tol} g)")
        out[sensor] = {"M": M.flatten().round(6).tolist(), "b": b.round(6).tolist()}
    print("\nJSON " + json.dumps(out))
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
