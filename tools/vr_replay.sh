#!/usr/bin/env bash
# vr_replay.sh -- the 5 minute real VR session (2026-11-19) replayed in the sim, and compared with the real recording.
#   tools/vr_replay.sh run SUFFIX                  # needs ./fr3 up mujoco (FR3_SCENE=... picks the model): home, gains 900/30, stream, gains back
#   tools/vr_replay.sh compare SUFFIX [SUFFIX ...] # newest data/logs/vr5min<SUFFIX>_sim_*.csv of each suffix against the real file
#   other sessions: NAME=vr1 REAL=PreNov26/vr_1_real_20261119_084028_intro.csv KT=300 KR=60 MARGIN=0.01 tools/vr_replay.sh run|compare ...
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
case "${1:-}" in
  run) s="${2:?suffix like _v4a}"
       ./fr3 run sim 00 >/dev/null 2>&1 || { echo "no sim stack answering: ./fr3 up mujoco"; exit 1; }
       ./fr3 run sim 08 --yes >/dev/null 2>&1
       ./fr3 setk sim ${KT:-900} ${KR:-30} >/dev/null
       ./fr3 run sim vr_replay.py --log "${NAME:-vr5min}$s" --yes --lin-speed 0.05 ${REAL:+--real $REAL} ${MARGIN:+--margin $MARGIN}; rc=$?
       ./fr3 setk sim 300 15 >/dev/null
       exit $rc;;
  compare) shift; [ $# -ge 1 ] || { echo "usage: $0 compare SUFFIX [SUFFIX ...]"; exit 2; }
       files=()
       for s in "$@"; do f=$(ls -t data/logs/${NAME:-vr5min}${s}_sim_*.csv data/logs/*/${NAME:-vr5min}${s}_sim_*.csv 2>/dev/null | head -1)
         [ -n "$f" ] && files+=("/w/$f") || echo "no sim log for $s"; done
       [ ${#files[@]} -gt 0 ] || exit 1
       exec docker run --rm -v "$PWD":/w:ro -e FR3_LOG_DIR=/w/data/logs --entrypoint python3 asu-fr3:0.1.0-dev /w/tools/vr_replay.py ${REAL:+--real $REAL} --compare "${files[@]}";;
  *) sed -n 2,4p "$0"; exit 2;;
esac
