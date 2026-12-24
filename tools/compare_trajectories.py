#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Equivalence check between trajectories.

Poses are matched by timestamp (no alignment). Input: TUM-like text `t x y z qx qy qz qw`.

  compare_trajectories.py REF.txt OTHER.txt [OTHER2.txt ...] [--tol-p 0.001] [--tol-r-deg 0.01] [--dt 1e-6]
  compare_trajectories.py --pairwise run1.txt run2.txt ...     # spread S among runs of the same build

Exit code 0 if every comparison passes, 1 otherwise.
"""
import argparse
import itertools
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def load(path):
    a = np.loadtxt(path, ndmin=2)
    if a.shape[1] < 8:
        raise SystemExit(f"{path}: expected 8 columns, got {a.shape[1]}")
    return a[:, :8]


def compare(ref, oth, dt):
    i = j = 0
    pairs = []
    while i < len(ref) and j < len(oth):
        d = oth[j, 0] - ref[i, 0]
        if abs(d) <= dt:
            pairs.append((i, j)); i += 1; j += 1
        elif d < 0:
            j += 1
        else:
            i += 1
    if not pairs:
        return None
    ii, jj = map(np.array, zip(*pairs))
    dp = np.linalg.norm(ref[ii, 1:4] - oth[jj, 1:4], axis=1)
    r1 = Rotation.from_quat(ref[ii, 4:8]); r2 = Rotation.from_quat(oth[jj, 4:8])
    dr = np.degrees((r1.inv() * r2).magnitude())
    first = int(np.argmax(dp > 1e-9)) if np.any(dp > 1e-9) else -1
    return dict(n_ref=len(ref), n_oth=len(oth), n_match=len(pairs),
                max_dp=dp.max(), mean_dp=dp.mean(), final_dp=dp[-1], max_dr=dr.max(),
                first_diff_t=(ref[ii[first], 0] - ref[0, 0]) if first >= 0 else None)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+")
    ap.add_argument("--pairwise", action="store_true", help="compare every pair instead of first-vs-rest")
    ap.add_argument("--tol-p", type=float, default=1e-3, help="max position difference [m]")
    ap.add_argument("--tol-r-deg", type=float, default=0.01, help="max rotation difference [deg]")
    ap.add_argument("--dt", type=float, default=1e-6, help="timestamp match tolerance [s]")
    a = ap.parse_args()
    if len(a.files) < 2:
        ap.error("need at least two trajectory files")
    trajs = {f: load(f) for f in a.files}
    pairs = list(itertools.combinations(a.files, 2)) if a.pairwise else [(a.files[0], f) for f in a.files[1:]]
    ok = True
    agg_dp = agg_dr = 0.0
    counts_equal = True
    print(f"{'ref':<28} {'other':<28} {'n_ref':>6} {'n_oth':>6} {'match':>6} {'max|dp| m':>11} {'mean|dp| m':>11} "
          f"{'final|dp| m':>11} {'max dR deg':>10} {'1st diff s':>10}  result")
    for r, o in pairs:
        c = compare(trajs[r], trajs[o], a.dt)
        if c is None:
            print(f"{r:<28} {o:<28} no matching timestamps  FAIL"); ok = False; continue
        same_n = c["n_ref"] == c["n_oth"] == c["n_match"]
        good = same_n and c["max_dp"] <= a.tol_p and c["max_dr"] <= a.tol_r_deg
        ok &= good
        counts_equal &= same_n
        agg_dp = max(agg_dp, c["max_dp"]); agg_dr = max(agg_dr, c["max_dr"])
        fd = "-" if c["first_diff_t"] is None else f"{c['first_diff_t']:.1f}"
        print(f"{r[-28:]:<28} {o[-28:]:<28} {c['n_ref']:>6} {c['n_oth']:>6} {c['n_match']:>6} {c['max_dp']:>11.6f} "
              f"{c['mean_dp']:>11.6f} {c['final_dp']:>11.6f} {c['max_dr']:>10.5f} {fd:>10}  {'PASS' if good else 'FAIL'}")
    print(f"\nmax over {len(pairs)} pair(s): S_p = {agg_dp:.6f} m, S_r = {agg_dr:.5f} deg, "
          f"pose counts {'equal' if counts_equal else 'DIFFER'}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
