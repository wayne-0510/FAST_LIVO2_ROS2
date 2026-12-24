#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Controlled paired/randomized performance study harness for fast_livo_offline.

Implements Stage 2A/2B measurement protocol:
- Fresh process launch per sample, pinned to cpu0, single-threaded.
- Pre-warms page cache once before formal timing.
- Paired randomized order (recorded RNG seed) for A/A and A/B studies.
- Per-launch scalar = mean frame time (LIO, VIO, Total); never treats frames as independent.
- Paired log-ratio log(new / base) with 95% Student-t CI; zero outlier deletion.
- Records /proc/loadavg, cpu0 frequency telemetry, binary SHA-256, and optional THP/HugePage usage.
- Computes required pair counts from both point SD and 95% upper CI bound on SD.
"""

import argparse
import csv
import hashlib
import json
import math
import os
import random
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
from scipy import stats


METRICS = ("lio", "vio", "total")


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.resolve().open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def read_loadavg() -> str:
    return Path("/proc/loadavg").read_text().strip()


def read_cpu_freq_mhz(cpu: int = 0) -> float | None:
    p = Path(f"/sys/devices/system/cpu/cpu{cpu}/cpufreq/scaling_cur_freq")
    try:
        return int(p.read_text().strip()) / 1000.0
    except Exception:
        return None


def read_power_policy() -> dict:
    def _rd(path: str) -> str:
        try:
            return Path(path).read_text().strip()
        except Exception:
            return "unknown"

    return {
        "scaling_driver": _rd("/sys/devices/system/cpu/cpu0/cpufreq/scaling_driver"),
        "scaling_governor": _rd("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"),
        "epp": _rd("/sys/devices/system/cpu/cpu0/cpufreq/energy_performance_preference"),
        "no_turbo": _rd("/sys/devices/system/cpu/intel_pstate/no_turbo"),
        "thp_enabled": _rd("/sys/kernel/mm/transparent_hugepage/enabled"),
    }


def read_smaps_rollup(pid: int) -> dict[str, int]:
    out: dict[str, int] = {}
    try:
        for line in Path(f"/proc/{pid}/smaps_rollup").read_text().splitlines():
            for key in ("Rss:", "Pss:", "AnonHugePages:", "ShmemPmdMapped:", "FilePmdMapped:"):
                if line.startswith(key):
                    parts = line.split()
                    if len(parts) >= 2:
                        out[key[:-1]] = int(parts[1])  # kB
    except Exception:
        pass
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("HugetlbPages:"):
                parts = line.split()
                if len(parts) >= 2:
                    out["HugetlbPages"] = int(parts[1])
    except Exception:
        pass
    return out


def prewarm_bag(bag_dir: Path) -> float:
    t0 = time.monotonic()
    total_bytes = 0
    for p in sorted(bag_dir.glob("*.mcap")):
        with p.open("rb") as f:
            while True:
                buf = f.read(4 << 20)
                if not buf:
                    break
                total_bytes += len(buf)
    elapsed = time.monotonic() - t0
    print(f"Pre-warmed page cache for {bag_dir} ({total_bytes / (1<<20):.1f} MiB in {elapsed:.2f} s)")
    return elapsed


def parse_timings_csv(csv_path: Path) -> dict[str, float]:
    lio_vals: list[float] = []
    vio_vals: list[float] = []
    tot_vals: list[float] = []
    with csv_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            stage = row["stage"].strip().lower()
            tot_vals.append(float(row["total_ms"]))
            if stage in ("lio", "lo"):
                lio_vals.append(float(row["lio_ms"]))
            elif stage == "vio":
                vio_vals.append(float(row["vio_ms"]))
    if not lio_vals or not tot_vals:
        raise RuntimeError(f"Empty or malformed timings.csv: {csv_path}")
    return {
        "n_lio": len(lio_vals),
        "n_vio": len(vio_vals),
        "n_total": len(tot_vals),
        "lio": float(np.mean(lio_vals)),
        "vio": float(np.mean(vio_vals)) if vio_vals else 0.0,
        "total": float(np.mean(tot_vals)),
    }


def parse_env_pairs(pairs: list[str]) -> dict[str, str]:
    env: dict[str, str] = {}
    for item in pairs:
        if "=" not in item:
            raise ValueError(f"Invalid env spec (expected KEY=VAL): {item}")
        k, v = item.split("=", 1)
        env[k] = v
    return env


def run_single_launch(
    bin_path: Path,
    bag_dir: Path,
    params_yaml: Path,
    run_dir: Path,
    cpu: int,
    extra_env: dict[str, str],
    lib_prefix: Path | None,
    ref_traj: Path | None,
    sample_smaps: bool,
) -> dict:
    run_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OPENCV_NUM_THREADS"):
        env.pop(k, None)
    if lib_prefix is not None:
        ld_paths = []
        for sub in ("livox_ros_driver2/lib", "fast_livo_core/lib", "fast_livo_ros2/lib"):
            cand = lib_prefix / sub
            if cand.is_dir():
                ld_paths.append(str(cand))
        if ld_paths:
            prev = env.get("LD_LIBRARY_PATH", "")
            env["LD_LIBRARY_PATH"] = ":".join(ld_paths + ([prev] if prev else []))
    env.update(extra_env)

    cmd = [
        "taskset",
        "-c",
        str(cpu),
        str(bin_path),
        str(bag_dir),
        "--params",
        str(params_yaml),
        "--out",
        str(run_dir),
        "--threads",
        "1",
    ]

    load_before = read_loadavg()
    freqs: list[float] = []
    peak_smaps: dict[str, int] = {}
    stop_event = threading.Event()

    stdout_path = run_dir / "stdout.log"
    t0 = time.monotonic()
    with stdout_path.open("w") as out_f:
        proc = subprocess.Popen(cmd, stdout=out_f, stderr=subprocess.STDOUT, env=env)

        def _sampler() -> None:
            while not stop_event.is_set():
                f_mhz = read_cpu_freq_mhz(cpu)
                if f_mhz is not None:
                    freqs.append(f_mhz)
                if sample_smaps:
                    sm = read_smaps_rollup(proc.pid)
                    for k, v in sm.items():
                        if v > peak_smaps.get(k, 0):
                            peak_smaps[k] = v
                stop_event.wait(0.20)

        sampler_t = threading.Thread(target=_sampler, daemon=True)
        sampler_t.start()
        rc = proc.wait()
        stop_event.set()
        sampler_t.join(timeout=2.0)

    wall_s = time.monotonic() - t0
    load_after = read_loadavg()
    if rc != 0:
        tail = stdout_path.read_text()[-2000:]
        raise RuntimeError(f"Launch failed (rc={rc}) for {cmd}:\n{tail}")

    timings = parse_timings_csv(run_dir / "timings.csv")
    traj_path = run_dir / "traj_exact.txt"
    traj_sha = sha256_file(traj_path)
    traj_poses = sum(1 for _ in traj_path.open("r"))

    diff_exact = None
    if ref_traj is not None:
        diff_exact = (traj_path.read_bytes() == ref_traj.read_bytes())

    return {
        "run_dir": str(run_dir),
        "wall_s": wall_s,
        "load_before": load_before,
        "load_after": load_after,
        "cpu_freq_n": len(freqs),
        "cpu_freq_min_mhz": min(freqs) if freqs else None,
        "cpu_freq_med_mhz": float(statistics.median(freqs)) if freqs else None,
        "cpu_freq_mean_mhz": float(np.mean(freqs)) if freqs else None,
        "cpu_freq_max_mhz": max(freqs) if freqs else None,
        "peak_smaps_kb": peak_smaps,
        "traj_poses": traj_poses,
        "traj_sha256": traj_sha,
        "diff_exact_vs_ref": diff_exact,
        **timings,
    }


def min_pairs_for_halfwidth(sd_log: float, target_halfwidth_log: float = math.log(1.01)) -> int:
    """Exact minimum N >= 2 where t_{0.975, N-1} * sd / sqrt(N) <= target_halfwidth_log."""
    if sd_log <= 0.0:
        return 2
    for n in range(2, 10001):
        t_crit = float(stats.t.ppf(0.975, df=n - 1))
        hw = t_crit * sd_log / math.sqrt(n)
        if hw <= target_halfwidth_log:
            return n
    return 10001


def analyze_paired_logs(
    base_vals: list[float],
    new_vals: list[float],
    threshold_pct: float = 2.0,
) -> dict:
    assert len(base_vals) == len(new_vals) and len(base_vals) >= 2
    n = len(base_vals)
    diffs = np.log(np.asarray(new_vals, dtype=float) / np.asarray(base_vals, dtype=float))
    mean_d = float(np.mean(diffs))
    sd_d = float(np.std(diffs, ddof=1))
    se_d = sd_d / math.sqrt(n)
    t_crit = float(stats.t.ppf(0.975, df=n - 1))
    hw = t_crit * se_d
    ci_lo = mean_d - hw
    ci_hi = mean_d + hw

    # 95% one-sided upper confidence bound on SD: sd * sqrt((n-1) / chi2_{0.05, n-1})
    chi2_lo_95 = float(stats.chi2.ppf(0.05, df=n - 1))
    sd_upper_95 = sd_d * math.sqrt((n - 1) / chi2_lo_95)

    # Also compute exact required N for 95% CI half-width <= ln(1.01) (~1%)
    target_hw = math.log(1.01)
    n_req_point = min_pairs_for_halfwidth(sd_d, target_hw)
    n_req_upper95 = min_pairs_for_halfwidth(sd_upper_95, target_hw)

    def _rec(n_req: int) -> str | int:
        if n_req > 20:
            return f"reference_only (need {n_req} > 20)"
        return max(10, n_req)

    thresh_log = math.log(1.0 + threshold_pct / 100.0)
    if ci_hi < thresh_log:
        decision = "PASS"
    elif ci_lo > thresh_log:
        decision = "FAIL"
    else:
        decision = "INCONCLUSIVE"

    return {
        "n_pairs": n,
        "base_mean_ms": float(np.mean(base_vals)),
        "base_sd_ms": float(np.std(base_vals, ddof=1)),
        "base_cv_pct": float(np.std(base_vals, ddof=1) / np.mean(base_vals) * 100.0),
        "new_mean_ms": float(np.mean(new_vals)),
        "new_sd_ms": float(np.std(new_vals, ddof=1)),
        "new_cv_pct": float(np.std(new_vals, ddof=1) / np.mean(new_vals) * 100.0),
        "mean_log": mean_d,
        "sd_log": sd_d,
        "sd_upper95_log": sd_upper_95,
        "ci95_lo_log": ci_lo,
        "ci95_hi_log": ci_hi,
        "halfwidth_log": hw,
        "mean_pct": (math.exp(mean_d) - 1.0) * 100.0,
        "sd_pct_approx": sd_d * 100.0,
        "sd_upper95_pct_approx": sd_upper_95 * 100.0,
        "ci95_lo_pct": (math.exp(ci_lo) - 1.0) * 100.0,
        "ci95_hi_pct": (math.exp(ci_hi) - 1.0) * 100.0,
        "halfwidth_pct_approx": hw * 100.0,
        "contains_zero": bool(ci_lo <= 0.0 <= ci_hi),
        "decision_vs_2pct": decision,
        "n_req_point": n_req_point,
        "n_rec_point": _rec(n_req_point),
        "n_req_upper95": n_req_upper95,
        "n_rec_upper95": _rec(n_req_upper95),
        "per_pair_log": [float(x) for x in diffs],
        "per_pair_pct": [(math.exp(float(x)) - 1.0) * 100.0 for x in diffs],
    }


def overall_decision(metric_stats: dict[str, dict]) -> str:
    decs = [metric_stats[m]["decision_vs_2pct"] for m in METRICS]
    if "FAIL" in decs:
        return "FAIL"
    if "INCONCLUSIVE" in decs:
        return "INCONCLUSIVE"
    return "PASS"


def analyze_unpaired_noise(default_vals: list[float], huge_vals: list[float]) -> dict:
    def _grp(vals: list[float]) -> dict:
        arr = np.asarray(vals, dtype=float)
        log_arr = np.log(arr)
        sd_log = float(np.std(log_arr, ddof=1))
        n = len(arr)
        chi2_lo = float(stats.chi2.ppf(0.05, df=n - 1))
        chi2_hi = float(stats.chi2.ppf(0.95, df=n - 1))
        return {
            "n": n,
            "mean_ms": float(np.mean(arr)),
            "median_ms": float(np.median(arr)),
            "sd_ms": float(np.std(arr, ddof=1)),
            "min_ms": float(np.min(arr)),
            "max_ms": float(np.max(arr)),
            "range_pct": float((np.max(arr) - np.min(arr)) / np.median(arr) * 100.0),
            "cv_pct": float(np.std(arr, ddof=1) / np.mean(arr) * 100.0),
            "sd_log": sd_log,
            "sd_log_ci90": [
                sd_log * math.sqrt((n - 1) / chi2_hi),
                sd_log * math.sqrt((n - 1) / chi2_lo),
            ],
        }

    g_def = _grp(default_vals)
    g_hp = _grp(huge_vals)
    sd_ratio = g_def["sd_log"] / g_hp["sd_log"] if g_hp["sd_log"] > 0 else float("inf")
    # Two-sided F test on log variances (df1 = n-1, df2 = n-1)
    f_stat = (g_def["sd_log"] ** 2) / (g_hp["sd_log"] ** 2) if g_hp["sd_log"] > 0 else float("inf")
    df1 = g_def["n"] - 1
    df2 = g_hp["n"] - 1
    p_val_f = 2.0 * min(float(stats.f.cdf(f_stat, df1, df2)), float(stats.f.sf(f_stat, df1, df2)))
    speed_shift_pct = (g_hp["mean_ms"] / g_def["mean_ms"] - 1.0) * 100.0
    return {
        "default": g_def,
        "hugepage": g_hp,
        "sd_ratio_default_over_hugepage": sd_ratio,
        "f_stat": f_stat,
        "f_test_two_sided_p": p_val_f,
        "mean_shift_hugepage_vs_default_pct": speed_shift_pct,
    }


def write_summary_md(summary: dict, out_path: Path) -> None:
    lines: list[str] = []
    lines.append(f"# Perf Study Summary: {summary['label']}")
    lines.append(f"- Mode: `{summary['mode']}` | Seed: `{summary['seed']}` | CPU: `cpu{summary['cpu']}`")
    lines.append(f"- Bag: `{summary['bag']}`")
    lines.append(f"- Binary A (base): `{summary['bin_a']}` (sha256 `{summary['bin_a_sha256'][:16]}...`) env=`{summary['env_a']}`")
    lines.append(f"- Binary B (new):  `{summary['bin_b']}` (sha256 `{summary['bin_b_sha256'][:16]}...`) env=`{summary['env_b']}`")
    lines.append(f"- Power policy: `{summary['power_policy']}`")
    lines.append(f"- Total elapsed: `{summary['total_elapsed_s']:.1f} s`")
    lines.append("")

    if summary["mode"] in ("aa", "ab"):
        lines.append(f"## Paired Log-Ratio Analysis (Overall vs +2.0%: **{summary['overall_decision']}**)")
        lines.append("| Metric | Base mean [ms] | New mean [ms] | Mean Δ [%] | Paired SD [%] | 95% t-CI [%] | CI half-width [%] | Contains 0 | vs +2% | N (point) | N (95% upper SD) |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|---|")
        for m in METRICS:
            st = summary["paired_stats"][m]
            lines.append(
                f"| {m.upper()} | {st['base_mean_ms']:.3f} | {st['new_mean_ms']:.3f} | "
                f"{st['mean_pct']:+.3f}% | {st['sd_pct_approx']:.3f}% (u95={st['sd_upper95_pct_approx']:.3f}%) | "
                f"[{st['ci95_lo_pct']:+.3f}%, {st['ci95_hi_pct']:+.3f}%] | ±{st['halfwidth_pct_approx']:.3f}% | "
                f"{st['contains_zero']} | **{st['decision_vs_2pct']}** | {st['n_rec_point']} (raw {st['n_req_point']}) | {st['n_rec_upper95']} (raw {st['n_req_upper95']}) |"
            )
        lines.append("")
    elif summary["mode"] == "hugepage-noise":
        lines.append("## Launch-to-Launch Noise: Default vs Hugepages")
        lines.append("| Metric | Default mean [ms] (SD/CV) | Hugepage mean [ms] (SD/CV) | SD ratio (Def/HP) | F-test p | Mean shift (HP vs Def) |")
        lines.append("|---|---|---|---|---|---|")
        for m in METRICS:
            st = summary["noise_stats"][m]
            d = st["default"]
            h = st["hugepage"]
            lines.append(
                f"| {m.upper()} | {d['mean_ms']:.3f} ({d['sd_ms']:.3f} ms / {d['cv_pct']:.2f}%) | "
                f"{h['mean_ms']:.3f} ({h['sd_ms']:.3f} ms / {h['cv_pct']:.2f}%) | "
                f"{st['sd_ratio_default_over_hugepage']:.2f}x | {st['f_test_two_sided_p']:.3f} | "
                f"{st['mean_shift_hugepage_vs_default_pct']:+.2f}% |"
            )
        lines.append("")
        hp_anon = summary.get("hugepage_verification", {})
        lines.append(f"- Hugepage verification (`smaps_rollup` peak AnonHugePages kB): `{hp_anon}`")
        lines.append("")

    out_path.write_text("\n".join(lines) + "\n")


def main() -> int:
    parser = argparse.ArgumentParser(description="Controlled paired/randomized perf study runner.")
    parser.add_argument("--mode", required=True, choices=["aa", "ab", "hugepage-noise"])
    parser.add_argument("--label", required=True)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--params", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--bin-a", required=True, type=Path)
    parser.add_argument("--bin-b", type=Path, default=None)
    parser.add_argument("--lib-prefix-a", type=Path, default=None)
    parser.add_argument("--lib-prefix-b", type=Path, default=None)
    parser.add_argument("--env-a", nargs="*", default=[])
    parser.add_argument("--env-b", nargs="*", default=[])
    parser.add_argument("--pairs", type=int, default=10, help="Number of pairs (or launches per group for hugepage-noise)")
    parser.add_argument("--seed", type=int, default=20261222)
    parser.add_argument("--cpu", type=int, default=0)
    parser.add_argument("--ref-traj", type=Path, default=None)
    parser.add_argument("--sample-smaps", action="store_true")
    parser.add_argument("--skip-prewarm", action="store_true")
    parser.add_argument(
        "--balanced-order",
        action="store_true",
        help="Randomize equal counts of (A,B) and (B,A) pairs to cancel monotonic drift",
    )
    args = parser.parse_args()

    bin_a = args.bin_a.resolve()
    bin_b = (args.bin_b if args.bin_b is not None else args.bin_a).resolve()
    env_a = parse_env_pairs(args.env_a)
    env_b = parse_env_pairs(args.env_b)
    if args.mode == "hugepage-noise" and not env_b:
        env_b = {"GLIBC_TUNABLES": "glibc.malloc.hugetlb=1"}

    args.out.mkdir(parents=True, exist_ok=True)
    rng = random.Random(args.seed)
    power = read_power_policy()

    t_study_start = time.monotonic()
    prewarm_s = 0.0 if args.skip_prewarm else prewarm_bag(args.bag)

    launches: list[dict] = []
    schedule: list[tuple[int, str]] = []

    if args.mode in ("aa", "ab"):
        if args.balanced_order:
            n_ab = args.pairs // 2
            pair_orders = [["A", "B"]] * n_ab + [["B", "A"]] * (args.pairs - n_ab)
            rng.shuffle(pair_orders)
        else:
            pair_orders = [
                (["A", "B"] if rng.random() < 0.5 else ["B", "A"])
                for _ in range(args.pairs)
            ]
        for pair_idx, order in enumerate(pair_orders, start=1):
            for arm in order:
                schedule.append((pair_idx, arm))
    else:
        arms = ["A"] * args.pairs + ["B"] * args.pairs
        rng.shuffle(arms)
        for idx, arm in enumerate(arms, start=1):
            schedule.append((idx, arm))

    sample_smaps = args.sample_smaps or (args.mode == "hugepage-noise")

    for seq_idx, (pair_or_idx, arm) in enumerate(schedule, start=1):
        b_path = bin_a if arm == "A" else bin_b
        l_pref = args.lib_prefix_a if arm == "A" else args.lib_prefix_b
        e_map = env_a if arm == "A" else env_b
        tag = f"seq{seq_idx:02d}_p{pair_or_idx:02d}_{arm}"
        run_dir = args.out / "launches" / tag
        rec = run_single_launch(
            bin_path=b_path,
            bag_dir=args.bag,
            params_yaml=args.params,
            run_dir=run_dir,
            cpu=args.cpu,
            extra_env=e_map,
            lib_prefix=l_pref,
            ref_traj=args.ref_traj,
            sample_smaps=sample_smaps,
        )
        rec["seq_idx"] = seq_idx
        rec["pair_idx"] = pair_or_idx
        rec["arm"] = arm
        rec["env"] = e_map
        launches.append(rec)
        hp_str = ""
        if sample_smaps:
            hp_str = f" AnonHP={rec['peak_smaps_kb'].get('AnonHugePages', 0)}kB Rss={rec['peak_smaps_kb'].get('Rss', 0)}kB"
        print(
            f"[{args.label}] {tag}: LIO={rec['lio']:.3f} VIO={rec['vio']:.3f} TOT={rec['total']:.3f} ms "
            f"| cpu0={rec['cpu_freq_med_mhz']:.0f} MHz | load={rec['load_before'].split()[0]}->{rec['load_after'].split()[0]}"
            f"{hp_str}"
        )

    total_elapsed_s = time.monotonic() - t_study_start

    # Write per-launch CSV
    csv_fields = [
        "seq_idx", "pair_idx", "arm", "lio", "vio", "total", "n_lio", "n_vio", "n_total",
        "wall_s", "cpu_freq_min_mhz", "cpu_freq_med_mhz", "cpu_freq_mean_mhz", "cpu_freq_max_mhz",
        "load_before", "load_after", "traj_poses", "traj_sha256", "diff_exact_vs_ref",
        "peak_rss_kb", "peak_anon_hugepages_kb", "peak_hugetlb_kb", "run_dir",
    ]
    with (args.out / "launches.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=csv_fields)
        w.writeheader()
        for r in launches:
            w.writerow({
                **{k: r[k] for k in csv_fields if k in r},
                "peak_rss_kb": r["peak_smaps_kb"].get("Rss", ""),
                "peak_anon_hugepages_kb": r["peak_smaps_kb"].get("AnonHugePages", ""),
                "peak_hugetlb_kb": r["peak_smaps_kb"].get("HugetlbPages", ""),
            })

    summary: dict = {
        "label": args.label,
        "mode": args.mode,
        "seed": args.seed,
        "cpu": args.cpu,
        "pairs": args.pairs,
        "bag": str(args.bag.resolve()),
        "params": str(args.params.resolve()),
        "bin_a": str(bin_a),
        "bin_a_sha256": sha256_file(bin_a),
        "env_a": env_a,
        "bin_b": str(bin_b),
        "bin_b_sha256": sha256_file(bin_b),
        "env_b": env_b,
        "power_policy": power,
        "prewarm_s": prewarm_s,
        "total_elapsed_s": total_elapsed_s,
        "schedule": schedule,
        "all_traj_hashes": sorted({r["traj_sha256"] for r in launches}),
        "all_diff_exact_vs_ref": (
            all(r["diff_exact_vs_ref"] for r in launches) if args.ref_traj else None
        ),
    }

    if args.mode in ("aa", "ab"):
        by_pair: dict[int, dict[str, dict]] = {}
        for r in launches:
            by_pair.setdefault(r["pair_idx"], {})[r["arm"]] = r
        paired_stats: dict[str, dict] = {}
        for m in METRICS:
            a_vals = [by_pair[p]["A"][m] for p in sorted(by_pair)]
            b_vals = [by_pair[p]["B"][m] for p in sorted(by_pair)]
            paired_stats[m] = analyze_paired_logs(a_vals, b_vals, threshold_pct=2.0)
        summary["paired_stats"] = paired_stats
        summary["overall_decision"] = overall_decision(paired_stats)
    else:
        a_recs = [r for r in launches if r["arm"] == "A"]
        b_recs = [r for r in launches if r["arm"] == "B"]
        summary["noise_stats"] = {
            m: analyze_unpaired_noise([r[m] for r in a_recs], [r[m] for r in b_recs])
            for m in METRICS
        }
        summary["hugepage_verification"] = {
            "default_anon_hugepages_kb": [r["peak_smaps_kb"].get("AnonHugePages", 0) for r in a_recs],
            "hugepage_anon_hugepages_kb": [r["peak_smaps_kb"].get("AnonHugePages", 0) for r in b_recs],
            "default_rss_kb": [r["peak_smaps_kb"].get("Rss", 0) for r in a_recs],
            "hugepage_rss_kb": [r["peak_smaps_kb"].get("Rss", 0) for r in b_recs],
        }

    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    write_summary_md(summary, args.out / "summary.md")
    print((args.out / "summary.md").read_text())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
