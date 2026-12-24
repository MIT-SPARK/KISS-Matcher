#!/usr/bin/env bash
# KITTI 10 m benchmark of the paper (Table I). Environment:
#   PAIRS    number of pairs, taken from the end of the list (default 30, sequence 10; 556 = the whole list)
#   DATA     folder for the KITTI files (default: a temporary folder; mount one to keep the 2.2 GB of the whole list)
#   OUT      folder for the transforms (default: a temporary folder)
#   METHODS  comma-separated list, see the header of kitti_benchmark.cpp
#   THREADS  default 2
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PAIRS=${PAIRS:-30}
WORK=$(mktemp -d)
DATA=${DATA:-$WORK/kitti}
OUT=${OUT:-$WORK/out}
METHODS=${METHODS:-kiss_gs_quatro,gicp_after_kiss,kiss_raw_quatro,teaser_gs_so3}
mkdir -p "$DATA" "$OUT"
tail -n "$PAIRS" "$HERE/kitti_10m_pairs.txt" > "$WORK/pairs.txt"
python3 "$HERE/fetch_kitti.py" "$WORK/pairs.txt" "$DATA"
python3 "$HERE/evaluate.py" init "$WORK/pairs.txt" "$DATA/poses" "$DATA/calib" "$OUT/initial.txt"
echo "refining the ground truth with G-ICP"
kitti_benchmark gt "$OUT/initial.txt" "$DATA" "$OUT/gt.txt" > "$OUT/gt.log" 2>&1
echo "registering $PAIRS pairs: $METHODS"
kitti_benchmark run "$WORK/pairs.txt" "$DATA" "$OUT/transforms" "$METHODS" "${THREADS:-2}" > "$OUT/run.log" 2>&1
python3 "$HERE/evaluate.py" score "$OUT/gt.txt" "$OUT/transforms"
