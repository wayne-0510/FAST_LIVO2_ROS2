#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compute Absolute Trajectory Error (ATE RMSE) with Umeyama SE(3) alignment (no scale).

Method:
  1. Nearest-neighbor timestamp matching against ground truth within 20 ms.
  2. Apply NTU-VIRAL IMU-to-prism offset T_B_prism = (-0.293656, -0.012288, -0.273095) m.
  3. Rigid SE(3) Umeyama alignment (rotation + translation, no scale, matching `evo_ape -a`).
  4. Report per-file matched count and ATE RMSE, plus mean ± std across multiple runs.

Usage:
  tools/compute_ate.py --gt gt.npy run1.txt run2.txt
  tools/compute_ate.py --bag eee_01.bag --save-gt gt.npy run1.txt
  tools/compute_ate.py --gt gt.npy --baseline-ate 0.0277 --max-diff 0.001 run1.txt

Exit code 0 on success, 1 if --baseline-ate check fails or no poses match.
"""
import argparse
from pathlib import Path

import numpy as np

DEFAULT_T_B_PRISM = np.array([-0.293656, -0.012288, -0.273095], dtype=np.float64)
DEFAULT_MAX_DT = 0.02
DEFAULT_GT_TOPIC = "/leica/pose/relative"


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    """Convert quaternion [qx, qy, qz, qw] to a 3x3 rotation matrix."""
    x, y, z, w = q
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def load_gt(path: Path) -> np.ndarray:
    """Load GT array of shape (N, 4): [t, x, y, z] from .npy or TUM-like text."""
    if path.suffix.lower() == ".npy":
        gt = np.load(path)
    else:
        gt = np.loadtxt(path, ndmin=2)
    if gt.ndim != 2 or gt.shape[1] < 4:
        raise SystemExit(f"{path}: expected at least 4 columns (t x y z), got shape {gt.shape}")
    gt = np.asarray(gt[:, :4], dtype=np.float64)
    if len(gt) > 1 and np.any(np.diff(gt[:, 0]) < 0.0):
        gt = gt[np.argsort(gt[:, 0], kind="mergesort")]
    return gt


def _extract_gt_inprocess(bag_path: Path, topic: str) -> np.ndarray:
    from rosbags.highlevel import AnyReader  # type: ignore

    rows = []
    with AnyReader([bag_path]) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            raise SystemExit(f"{bag_path}: topic '{topic}' not found in bag")
        for conn, _timestamp, rawdata in reader.messages(connections=conns):
            msg = reader.deserialize(rawdata, conn.msgtype)
            stamp = msg.header.stamp
            t = float(stamp.sec) + 1e-9 * float(stamp.nanosec)
            if hasattr(msg, "pose") and hasattr(msg.pose, "position"):
                p = msg.pose.position
            elif hasattr(msg, "point"):
                p = msg.point
            else:
                raise SystemExit(f"{bag_path}: unsupported message type '{conn.msgtype}' on '{topic}'")
            rows.append((t, float(p.x), float(p.y), float(p.z)))
    if not rows:
        raise SystemExit(f"{bag_path}: no messages read from topic '{topic}'")
    gt = np.asarray(rows, dtype=np.float64)
    if np.any(np.diff(gt[:, 0]) < 0.0):
        gt = gt[np.argsort(gt[:, 0], kind="mergesort")]
    return gt


def extract_gt_from_bag(bag_path: Path, topic: str = DEFAULT_GT_TOPIC) -> np.ndarray:
    """Extract [t, x, y, z] ground truth from a ROS 1 bag using `rosbags`."""
    if not bag_path.is_file():
        raise SystemExit(f"bag not found: {bag_path}")
    try:
        import rosbags  # noqa: F401

        return _extract_gt_inprocess(bag_path, topic)
    except ImportError:
        raise SystemExit("reading ground truth from a bag needs rosbags: pip install rosbags")


def save_gt(gt: np.ndarray, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.suffix.lower() == ".npy":
        np.save(path, gt)
    else:
        zeros = np.zeros((len(gt), 3), dtype=np.float64)
        ones = np.ones((len(gt), 1), dtype=np.float64)
        tum = np.hstack([gt[:, :4], zeros, ones])
        np.savetxt(path, tum, fmt="%.9f %.6f %.6f %.6f %.0f %.0f %.0f %.0f")


def load_traj(path: Path) -> np.ndarray:
    a = np.loadtxt(path, ndmin=2)
    if a.ndim != 2 or a.shape[1] < 8:
        raise SystemExit(f"{path}: expected at least 8 columns (t x y z qx qy qz qw), got shape {a.shape}")
    return np.asarray(a[:, :8], dtype=np.float64)


def compute_ate(
    traj: np.ndarray,
    gt: np.ndarray,
    t_b_prism: np.ndarray = DEFAULT_T_B_PRISM,
    max_dt: float = DEFAULT_MAX_DT,
) -> dict:
    """Compute matched count and Umeyama SE(3)-aligned (no scale) ATE RMSE."""
    est_pts = []
    gt_pts = []
    gt_t = gt[:, 0]
    for row in traj:
        t = row[0]
        i = int(np.searchsorted(gt_t, t))
        best = None
        best_dt = max_dt
        for j in (i - 1, i):
            if 0 <= j < len(gt_t):
                dt = abs(gt_t[j] - t)
                if dt < max_dt and (best is None or dt < best_dt):
                    best = j
                    best_dt = dt
        if best is None:
            continue
        est_pts.append(row[1:4] + quat_to_rot(row[4:8]) @ t_b_prism)
        gt_pts.append(gt[best, 1:4])

    if not est_pts:
        return dict(total=len(traj), matched=0, rmse=float("nan"), mean=float("nan"), max=float("nan"))

    P = np.asarray(est_pts, dtype=np.float64)
    G = np.asarray(gt_pts, dtype=np.float64)
    mp, mg = P.mean(axis=0), G.mean(axis=0)
    U, _s, Vt = np.linalg.svd((G - mg).T @ (P - mp))
    D = np.eye(3, dtype=np.float64)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ D @ Vt
    t_vec = mg - R @ mp
    err = np.linalg.norm((P @ R.T + t_vec) - G, axis=1)
    return dict(
        total=len(traj),
        matched=len(P),
        rmse=float(np.sqrt(np.mean(err ** 2))),
        mean=float(np.mean(err)),
        max=float(np.max(err)),
    )


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("trajectories", nargs="+", type=Path, help="TUM-like trajectory file(s): t x y z qx qy qz qw")
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--gt", type=Path, help="ground truth file (.npy or TUM-like text: t x y z ...)")
    src.add_argument("--bag", type=Path, help="ROS 1 bag to extract ground truth from (via rosbags)")
    ap.add_argument("--gt-topic", default=DEFAULT_GT_TOPIC, help=f"GT topic in bag (default: {DEFAULT_GT_TOPIC})")
    ap.add_argument("--save-gt", type=Path, help="optionally cache extracted GT to this path (.npy or .txt)")
    ap.add_argument(
        "--t-b-prism",
        type=float,
        nargs=3,
        metavar=("X", "Y", "Z"),
        default=DEFAULT_T_B_PRISM.tolist(),
        help="IMU-to-prism offset in body frame [m] (default: NTU-VIRAL -0.293656 -0.012288 -0.273095)",
    )
    ap.add_argument("--no-prism", action="store_true", help="disable T_B_prism offset (use 0 0 0)")
    ap.add_argument(
        "--max-dt",
        type=float,
        default=DEFAULT_MAX_DT,
        help=f"nearest-neighbor timestamp match tolerance [s] (default: {DEFAULT_MAX_DT})",
    )
    ap.add_argument("--baseline-ate", type=float, help="reference ATE RMSE [m] to check against")
    ap.add_argument(
        "--max-diff",
        type=float,
        default=0.001,
        help="maximum allowed |mean_ate - baseline_ate| [m] when --baseline-ate is set (default: 0.001)",
    )
    args = ap.parse_args()

    if args.gt is not None:
        gt = load_gt(args.gt)
    elif args.bag is not None:
        gt = extract_gt_from_bag(args.bag, args.gt_topic)
        if args.save_gt is not None:
            save_gt(gt, args.save_gt)
    else:
        raise SystemExit("no ground truth specified; pass --gt <file> or --bag <eee_01.bag>")

    if args.save_gt is not None and args.bag is None:
        save_gt(gt, args.save_gt)

    t_b_prism = np.zeros(3, dtype=np.float64) if args.no_prism else np.asarray(args.t_b_prism, dtype=np.float64)

    rmses = []
    ok = True
    for traj_path in args.trajectories:
        traj = load_traj(traj_path)
        res = compute_ate(traj, gt, t_b_prism=t_b_prism, max_dt=args.max_dt)
        if res["matched"] == 0:
            print(f"{traj_path}: matched 0/{res['total']} poses  FAIL")
            ok = False
            continue
        rmses.append(res["rmse"])
        print(
            f"{traj_path}: matched {res['matched']}/{res['total']}, "
            f"ATE rmse {res['rmse']:.4f} m ({res['rmse'] * 100.0:.2f} cm)"
        )

    if not rmses:
        return 1

    mean_ate = float(np.mean(rmses))
    std_ate = float(np.std(rmses, ddof=1)) if len(rmses) > 1 else 0.0
    if len(rmses) > 1:
        print(
            f"ATE summary ({len(rmses)} runs): "
            f"{mean_ate:.4f} ± {std_ate:.4f} m ({mean_ate * 100.0:.2f} ± {std_ate * 100.0:.2f} cm)"
        )

    if args.baseline_ate is not None:
        diff = abs(mean_ate - args.baseline_ate)
        passed = diff <= args.max_diff
        status = "PASS" if passed else "FAIL"
        print(
            f"Baseline check: |{mean_ate:.4f} - {args.baseline_ate:.4f}| = {diff:.4f} m "
            f"({diff * 1000.0:.2f} mm) vs max {args.max_diff:.4f} m ({args.max_diff * 1000.0:.2f} mm)  {status}"
        )
        ok &= passed

    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
