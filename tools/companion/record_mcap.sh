#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# Standalone companion MCAP bag recorder (isolated OS process, 8 GB RAM safe).
# Usage:
#   tools/companion/record_mcap.sh [--output-dir DIR] [--prefix NAME] [--namespace NS]
#       [--lidar-topic T] [--imu-topic T] [--image-topic T] [--image-transport raw|compressed]
#       [--record-imu-rate-odom] [--compression none|zstd]
#       [--sensor-qos reliable|sensor_data] [--qos-depth N] [--qos-profile-overrides-path PATH]
#       [--max-bag-size-bytes N] [--max-cache-size-bytes N]
set -euo pipefail

OUTPUT_DIR="/mnt/nvme/bags"
PREFIX="companion"
NAMESPACE=""
LIDAR_TOPIC="/livox/lidar"
IMU_TOPIC="/livox/imu"
IMAGE_TOPIC="/left_camera/image"
IMAGE_TRANSPORT="raw"
RECORD_IMU_RATE_ODOM=0
COMPRESSION="none"
SENSOR_QOS="reliable"
QOS_DEPTH="1000"
QOS_OVERRIDES_PATH=""
MAX_BAG_SIZE_BYTES="2147483648"
MAX_CACHE_SIZE_BYTES="104857600"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --output-dir) OUTPUT_DIR="$2"; shift 2 ;;
    --prefix) PREFIX="$2"; shift 2 ;;
    --namespace) NAMESPACE="$2"; shift 2 ;;
    --lidar-topic) LIDAR_TOPIC="$2"; shift 2 ;;
    --imu-topic) IMU_TOPIC="$2"; shift 2 ;;
    --image-topic) IMAGE_TOPIC="$2"; shift 2 ;;
    --image-transport) IMAGE_TRANSPORT="$2"; shift 2 ;;
    --record-imu-rate-odom) RECORD_IMU_RATE_ODOM=1; shift ;;
    --compression) COMPRESSION="$2"; shift 2 ;;
    --sensor-qos) SENSOR_QOS="$2"; shift 2 ;;
    --qos-depth) QOS_DEPTH="$2"; shift 2 ;;
    --qos-profile-overrides-path) QOS_OVERRIDES_PATH="$2"; shift 2 ;;
    --max-bag-size-bytes) MAX_BAG_SIZE_BYTES="$2"; shift 2 ;;
    --max-cache-size-bytes) MAX_CACHE_SIZE_BYTES="$2"; shift 2 ;;
    -h|--help)
      sed -n '3,9p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

case "$IMAGE_TRANSPORT" in
  raw) IMG_REC_TOPIC="$IMAGE_TOPIC" ;;
  compressed)
    if [[ "$IMAGE_TOPIC" == */compressed ]]; then
      IMG_REC_TOPIC="$IMAGE_TOPIC"
    else
      IMG_REC_TOPIC="${IMAGE_TOPIC}/compressed"
    fi
    ;;
  *)
    echo "Invalid --image-transport '$IMAGE_TRANSPORT' (expected 'raw' or 'compressed')" >&2
    exit 2
    ;;
esac

NS_CLEAN="${NAMESPACE#/}"
NS_CLEAN="${NS_CLEAN%/}"
if [[ -n "$NS_CLEAN" ]]; then
  NS_PREFIX="/${NS_CLEAN}"
else
  NS_PREFIX=""
fi

TOPICS=(
  "$LIDAR_TOPIC"
  "$IMU_TOPIC"
  "$IMG_REC_TOPIC"
  "${NS_PREFIX}/fast_livo/odometry"
)
if [[ "$RECORD_IMU_RATE_ODOM" -eq 1 ]]; then
  TOPICS+=("${NS_PREFIX}/fast_livo/odometry/imu_rate")
fi
TOPICS+=("/tf" "/tf_static")

mkdir -p "$OUTPUT_DIR"
STAMP="$(date +%Y%m%d_%H%M%S)"
BAG_URI="${OUTPUT_DIR}/${PREFIX}_${STAMP}"

if [[ -z "$QOS_OVERRIDES_PATH" ]]; then
  case "$SENSOR_QOS" in
    reliable) REC_REL="reliable" ;;
    sensor_data|best_effort) REC_REL="best_effort" ;;
    *)
      echo "Invalid --sensor-qos '$SENSOR_QOS' (expected 'reliable' or 'sensor_data')" >&2
      exit 2
      ;;
  esac
  if ! [[ "$QOS_DEPTH" =~ ^[1-9][0-9]*$ ]]; then
    echo "Invalid --qos-depth '$QOS_DEPTH' (expected positive integer)" >&2
    exit 2
  fi
  QOS_OVERRIDES_PATH="${OUTPUT_DIR}/.${PREFIX}_${STAMP}_qos_overrides.yaml"
  {
    for t in "${TOPICS[@]}"; do
      if [[ "$t" == "/tf_static" ]]; then
        continue
      fi
      if [[ "$t" == "$LIDAR_TOPIC" || "$t" == "$IMU_TOPIC" || "$t" == "$IMG_REC_TOPIC" ]]; then
        T_REL="$REC_REL"
      else
        # Keep LivoNode odometry and dynamic /tf subscriptions RELIABLE.
        T_REL="reliable"
      fi
      printf '%s:\n  reliability: %s\n  durability: volatile\n  history: keep_last\n  depth: %s\n' "$t" "$T_REL" "$QOS_DEPTH"
    done
  } > "$QOS_OVERRIDES_PATH"
fi

CMD=(
  ros2 bag record
  --storage mcap
  --output "$BAG_URI"
  --max-bag-size "$MAX_BAG_SIZE_BYTES"
  --max-cache-size "$MAX_CACHE_SIZE_BYTES"
  --qos-profile-overrides-path "$QOS_OVERRIDES_PATH"
)
if [[ -n "$COMPRESSION" && "$COMPRESSION" != "none" ]]; then
  CMD+=(--compression-mode file --compression-format "$COMPRESSION")
fi
CMD+=(--topics "${TOPICS[@]}")

exec "${CMD[@]}"
