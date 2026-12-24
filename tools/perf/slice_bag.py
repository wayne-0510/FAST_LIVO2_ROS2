#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Slice the prefix of a ROS 2 MCAP bag and verify byte-for-byte fidelity.

Records source metadata, time range, per-topic counts, and SHA-256 hashes in
<out>/slice_manifest.json so performance studies are 100% reproducible.
"""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

import rosbag2_py


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def find_mcap_files(bag_dir: Path) -> list[Path]:
    return sorted(bag_dir.glob("*.mcap"))


def git_head(repo_root: Path) -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(repo_root), "rev-parse", "HEAD"],
            text=True,
        ).strip()
    except Exception:
        return "unknown"


def slice_bag(
    src_dir: Path,
    out_dir: Path,
    fraction: float | None,
    duration_sec: float | None,
    topics_filter: list[str] | None,
) -> dict:
    if (fraction is None) == (duration_sec is None):
        raise ValueError("Specify exactly one of --fraction or --duration-sec")
    if fraction is not None and not (0.0 < fraction <= 1.0):
        raise ValueError(f"--fraction must be in (0, 1], got {fraction}")
    if duration_sec is not None and duration_sec <= 0.0:
        raise ValueError(f"--duration-sec must be > 0, got {duration_sec}")

    src_real, out_real = src_dir.resolve(), out_dir.resolve()
    if src_real == out_real or out_real in src_real.parents or src_real in out_real.parents:
        raise ValueError(f"--out must not overlap --src: {out_real}")
    if out_dir.exists():
        # Only ever delete a directory this tool produced.
        if not (out_dir / "slice_manifest.json").is_file():
            raise FileExistsError(f"Refusing to replace {out_dir}: no slice_manifest.json")
        shutil.rmtree(out_dir)

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(src_dir), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    meta = reader.get_metadata()
    start_ns = meta.starting_time.nanoseconds
    total_dur_ns = meta.duration.nanoseconds
    if fraction is not None:
        cutoff_ns = start_ns + int(total_dur_ns * fraction)
    else:
        cutoff_ns = start_ns + int(duration_sec * 1e9)

    all_topics = reader.get_all_topics_and_types()
    allowed_names = set(topics_filter) if topics_filter else {t.name for t in all_topics}
    selected_topics = [t for t in all_topics if t.name in allowed_names]
    if not selected_topics:
        raise RuntimeError(f"No matching topics in {src_dir}")

    if topics_filter:
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(allowed_names)))

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(out_dir), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )

    created_topics: list[rosbag2_py.TopicMetadata] = []
    skipped_topics: list[dict] = []
    for t in selected_topics:
        try:
            writer.create_topic(t)
            created_topics.append(t)
        except Exception as exc:
            if topics_filter:
                raise
            skipped_topics.append({"name": t.name, "type": t.type, "reason": str(exc)})

    created_names = {t.name for t in created_topics}
    if skipped_topics:
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(created_names)))

    per_topic_count: dict[str, int] = defaultdict(int)
    per_topic_first_ns: dict[str, int] = {}
    per_topic_last_ns: dict[str, int] = {}
    first_written_ns: int | None = None
    last_written_ns: int | None = None
    total_written = 0

    while reader.has_next():
        topic, data, ts_ns = reader.read_next()
        if topic not in created_names:
            continue
        if ts_ns > cutoff_ns:
            continue
        writer.write(topic, data, ts_ns)
        if first_written_ns is None:
            first_written_ns = ts_ns
        last_written_ns = ts_ns
        if topic not in per_topic_first_ns:
            per_topic_first_ns[topic] = ts_ns
        per_topic_last_ns[topic] = ts_ns
        per_topic_count[topic] += 1
        total_written += 1

    writer.close()

    # Strict byte-for-byte, order, and timestamp verification against source prefix
    v_src = rosbag2_py.SequentialReader()
    v_src.open(
        rosbag2_py.StorageOptions(uri=str(src_dir), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    v_src.set_filter(rosbag2_py.StorageFilter(topics=list(created_names)))

    v_out = rosbag2_py.SequentialReader()
    v_out.open(
        rosbag2_py.StorageOptions(uri=str(out_dir), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )

    verified_count = 0
    while v_out.has_next():
        out_topic, out_data, out_ts = v_out.read_next()
        # Advance source to next message within cutoff_ns
        matched = False
        while v_src.has_next():
            src_topic, src_data, src_ts = v_src.read_next()
            if src_ts > cutoff_ns:
                continue
            if (out_topic, out_ts, out_data) != (src_topic, src_ts, src_data):
                raise RuntimeError(
                    f"Verification mismatch at msg #{verified_count}: "
                    f"out=({out_topic},{out_ts},{len(out_data)}B) vs "
                    f"src=({src_topic},{src_ts},{len(src_data)}B)"
                )
            matched = True
            break
        if not matched:
            raise RuntimeError(f"Output has extra message #{verified_count}")
        verified_count += 1

    # Confirm no remaining source messages <= cutoff_ns
    while v_src.has_next():
        src_topic, _, src_ts = v_src.read_next()
        if src_ts <= cutoff_ns:
            raise RuntimeError(
                f"Source has uncopied message within cutoff: {src_topic} @ {src_ts}"
            )

    if verified_count != total_written:
        raise RuntimeError(f"Verified count {verified_count} != written {total_written}")

    src_mcaps = find_mcap_files(src_dir)
    out_mcaps = find_mcap_files(out_dir)

    repo_root = Path(__file__).resolve().parents[2]
    manifest = {
        "script": str(Path(__file__).resolve().relative_to(repo_root)),
        "git_head": git_head(repo_root),
        "command": " ".join(sys.argv),
        "source": {
            "path": str(src_dir.resolve()),
            "start_ns": start_ns,
            "duration_ns": total_dur_ns,
            "duration_sec": total_dur_ns * 1e-9,
            "total_messages": meta.message_count,
            "mcap_files": [
                {"name": p.name, "size_bytes": p.stat().st_size, "sha256": sha256_file(p)}
                for p in src_mcaps
            ],
        },
        "slice": {
            "path": str(out_dir.resolve()),
            "fraction": fraction,
            "duration_sec_requested": duration_sec,
            "cutoff_ns": cutoff_ns,
            "first_msg_ns": first_written_ns,
            "last_msg_ns": last_written_ns,
            "actual_duration_sec": (
                (last_written_ns - first_written_ns) * 1e-9
                if first_written_ns is not None and last_written_ns is not None
                else 0.0
            ),
            "total_messages": total_written,
            "verified_byte_exact_prefix": True,
            "topics": {
                t.name: {
                    "type": t.type,
                    "count": per_topic_count[t.name],
                    "first_ns": per_topic_first_ns.get(t.name),
                    "last_ns": per_topic_last_ns.get(t.name),
                }
                for t in created_topics
            },
            "skipped_topics": skipped_topics,
            "mcap_files": [
                {"name": p.name, "size_bytes": p.stat().st_size, "sha256": sha256_file(p)}
                for p in out_mcaps
            ],
        },
    }

    manifest_path = out_dir / "slice_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description="Slice prefix of a ROS 2 MCAP bag.")
    parser.add_argument("--src", required=True, type=Path, help="Source ROS 2 bag dir")
    parser.add_argument("--out", required=True, type=Path, help="Output sliced bag dir")
    parser.add_argument("--fraction", type=float, default=None, help="Prefix fraction (0, 1]")
    parser.add_argument("--duration-sec", type=float, default=None, help="Prefix duration in seconds")
    parser.add_argument(
        "--topics",
        nargs="+",
        default=None,
        help="Optional explicit list of topic names to include",
    )
    args = parser.parse_args()

    manifest = slice_bag(args.src, args.out, args.fraction, args.duration_sec, args.topics)
    s = manifest["slice"]
    print(
        f"Sliced {args.src.name} -> {args.out}: {s['total_messages']} msgs, "
        f"{s['actual_duration_sec']:.3f}s, byte-exact verified."
    )
    for tname, tinfo in s["topics"].items():
        print(f"  {tname} ({tinfo['type']}): {tinfo['count']} msgs")
    if s["skipped_topics"]:
        print(f"  skipped topics: {s['skipped_topics']}")
    for m in s["mcap_files"]:
        print(f"  mcap: {m['name']} ({m['size_bytes']} B) sha256={m['sha256']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
