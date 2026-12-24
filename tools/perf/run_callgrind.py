#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Valgrind/Callgrind instruction-count auxiliary measurement for Estimator::step.

Measures inclusive Ir (instruction reads) of fast_livo::Estimator::step and its
callees on a short bag slice. Repeats N times to verify determinism, and flags
> +1.0% increases as 'INVESTIGATE' (never standalone FAIL).

Limitations (explicitly documented):
- Blind to cache misses, TLB/paging/ASLR layout, and memory bandwidth stalls.
- Valgrind's synthetic CPU model may execute different ISA/branch paths than native.
- Cannot replace wall-clock timing.
"""

import argparse
import hashlib
import json
import os
import re
import subprocess
import time
from pathlib import Path


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.resolve().open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def parse_step_inclusive_ir(annotate_text: str) -> tuple[int, str, int]:
    """Return (step_inclusive_ir, matched_line, program_total_ir)."""
    total_ir = 0
    for line in annotate_text.splitlines():
        m = re.match(r"^\s*([0-9,]+)\s+\(100\.0%\)\s+PROGRAM TOTALS", line)
        if m:
            total_ir = int(m.group(1).replace(",", ""))
            break

    # Look for fast_livo::Estimator::step(...)
    best_ir = 0
    best_line = ""
    for line in annotate_text.splitlines():
        if "fast_livo::Estimator::step(" in line:
            m = re.match(r"^\s*([0-9,]+)\s+\(", line)
            if m:
                ir = int(m.group(1).replace(",", ""))
                if ir > best_ir:
                    best_ir = ir
                    best_line = line.strip()
    if best_ir == 0:
        raise RuntimeError(
            "Could not find fast_livo::Estimator::step(...) in callgrind_annotate output"
        )
    return best_ir, best_line, total_ir


def run_once(
    bin_path: Path,
    bag_dir: Path,
    params_yaml: Path,
    run_dir: Path,
    lib_prefix: Path | None,
) -> dict:
    run_dir.mkdir(parents=True, exist_ok=True)
    cg_out = run_dir / "callgrind.out"
    env = os.environ.copy()
    for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OPENCV_NUM_THREADS"):
        env.pop(k, None)
    if lib_prefix is not None:
        ld_paths = [
            str(lib_prefix / sub)
            for sub in ("livox_ros_driver2/lib", "fast_livo_core/lib", "fast_livo_ros2/lib")
            if (lib_prefix / sub).is_dir()
        ]
        if ld_paths:
            prev = env.get("LD_LIBRARY_PATH", "")
            env["LD_LIBRARY_PATH"] = ":".join(ld_paths + ([prev] if prev else []))

    cmd = [
        "valgrind",
        "--tool=callgrind",
        "--cache-sim=no",
        "--branch-sim=no",
        f"--callgrind-out-file={cg_out}",
        str(bin_path),
        str(bag_dir),
        "--params",
        str(params_yaml),
        "--out",
        str(run_dir),
        "--threads",
        "1",
    ]
    t0 = time.monotonic()
    with (run_dir / "valgrind.log").open("w") as logf:
        rc = subprocess.run(cmd, stdout=logf, stderr=subprocess.STDOUT, env=env).returncode
    wall_s = time.monotonic() - t0
    if rc != 0:
        raise RuntimeError(f"valgrind callgrind failed (rc={rc}): {(run_dir / 'valgrind.log').read_text()[-1500:]}")

    ann = subprocess.check_output(
        ["callgrind_annotate", "--inclusive=yes", "--auto=no", "--threshold=99.9", str(cg_out)],
        text=True,
    )
    (run_dir / "callgrind_annotate.txt").write_text(ann)
    step_ir, matched_line, total_ir = parse_step_inclusive_ir(ann)
    poses = sum(1 for _ in (run_dir / "traj_exact.txt").open("r"))
    return {
        "run_dir": str(run_dir),
        "wall_s": wall_s,
        "poses": poses,
        "step_inclusive_ir": step_ir,
        "program_total_ir": total_ir,
        "matched_line": matched_line,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Callgrind Estimator::step instruction counter.")
    parser.add_argument("--bin", required=True, type=Path)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--params", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--lib-prefix", type=Path, default=None)
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--compare-base-ir", type=int, default=None)
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    runs = []
    for i in range(1, args.repeats + 1):
        rec = run_once(args.bin.resolve(), args.bag, args.params, args.out / f"r{i}", args.lib_prefix)
        runs.append(rec)
        print(
            f"[callgrind r{i}/{args.repeats}] poses={rec['poses']} "
            f"step_Ir={rec['step_inclusive_ir']:,} total_Ir={rec['program_total_ir']:,} "
            f"({rec['wall_s']:.1f}s)"
        )

    irs = [r["step_inclusive_ir"] for r in runs]
    spread_pct = (max(irs) - min(irs)) / min(irs) * 100.0 if min(irs) > 0 else 0.0
    status = "STABLE" if spread_pct <= 0.01 else f"DRIFT ({spread_pct:.4f}%)"
    cmp_info = None
    if args.compare_base_ir is not None:
        delta_pct = (irs[0] / args.compare_base_ir - 1.0) * 100.0
        cmp_info = {
            "base_ir": args.compare_base_ir,
            "new_ir": irs[0],
            "delta_pct": delta_pct,
            "flag": "INVESTIGATE" if delta_pct > 1.0 else "OK",
        }

    summary = {
        "bin": str(args.bin.resolve()),
        "bin_sha256": sha256_file(args.bin),
        "bag": str(args.bag.resolve()),
        "repeats": args.repeats,
        "runs": runs,
        "min_ir": min(irs),
        "max_ir": max(irs),
        "spread_pct": spread_pct,
        "stability": status,
        "comparison": cmp_info,
        "limitations": [
            "Blind to cache misses, TLB/paging/ASLR layout, and memory bandwidth stalls.",
            "Valgrind synthetic CPU may take different ISA/branch paths than native execution.",
            "Auxiliary check only; > +1.0% flags INVESTIGATE, never standalone FAIL, cannot replace timing.",
        ],
    }
    (args.out / "callgrind_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"Callgrind stability: {status} (min={min(irs):,}, max={max(irs):,}, spread={spread_pct:.6f}%)")
    if cmp_info:
        print(f"Comparison vs base: {cmp_info['delta_pct']:+.4f}% -> {cmp_info['flag']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
