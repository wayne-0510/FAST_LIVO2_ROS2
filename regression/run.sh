#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# Replays the reference sequences offline and compares the trajectories bit for bit.
# Source install/setup.bash first. Usage: regression/run.sh [retail] [eee01]
#
#   DATA_DIR  directory holding the ROS 2 bags retail/ and eee01/ (default ~/Datasets/ros2)
#   REF_DIR   directory holding <sequence>.txt (default: the x86_64 references in this repository)
#   OUT_DIR   where trajectories and logs go (default output/regression)
#   THREADS   thread counts to test (default "1 4")
#   JOBS      replays to run at the same time (default 2; eee01 needs about 3 GB each)
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export CONFIG_DIR="$here/../fast_livo_ros2/config"
export DATA_DIR="${DATA_DIR:-$HOME/Datasets/ros2}"
export OUT_DIR="${OUT_DIR:-$here/../output/regression}"

if [ -z "${REF_DIR:-}" ] && [ "$(uname -m)" != x86_64 ]; then
  echo "The bundled references are for x86_64. Set REF_DIR to references made on this architecture." >&2
  exit 2
fi
export REF_DIR="${REF_DIR:-$here/reference}"

prefix="$(ros2 pkg prefix fast_livo_ros2)" || { echo "source install/setup.bash first" >&2; exit 2; }
export BIN="$prefix/lib/fast_livo_ros2/fast_livo_offline"

replay() {
  local seq="$1" threads="$2" params out
  case "$seq" in
    retail) params=avia.yaml ;;
    eee01) params=ntu_viral.yaml ;;
    *) echo "FAIL  unknown sequence: $seq"; return 1 ;;
  esac
  out="$OUT_DIR/${seq}_t$threads"
  rm -f "$out/traj_exact.txt"
  mkdir -p "$out"
  if ! "$BIN" "$DATA_DIR/$seq" --params "$CONFIG_DIR/$params" --threads "$threads" --out "$out" \
      > "$out/log.txt" 2>&1; then
    echo "FAIL  $seq threads=$threads: replay failed, see $out/log.txt"
    return 1
  fi
  if cmp -s "$out/traj_exact.txt" "$REF_DIR/$seq.txt"; then
    echo "OK    $seq threads=$threads: identical"
  else
    echo "FAIL  $seq threads=$threads: differs, compare with tools/compare_trajectories.py"
    return 1
  fi
}
export -f replay

[ $# -gt 0 ] || set -- retail eee01
for seq in "$@"; do
  for threads in ${THREADS:-1 4}; do
    echo "$seq $threads"
  done
done | xargs -P "${JOBS:-2}" -L 1 bash -c 'replay "$@"' _
