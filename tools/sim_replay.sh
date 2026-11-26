#!/usr/bin/env bash
# sim_replay.sh -- replay the 2026-11-19 real tests in the sim, or compare the replays with the real logs.
#   tools/sim_replay.sh run SUFFIX [--only NAME ...] [--list]     # needs ./fr3 up mujoco (FR3_SCENE=... picks the model)
#   [NAMES="name1 name2"] tools/sim_replay.sh compare SUFFIX [SUFFIX ...]   # sim against real per suffix (scripts/18_sim_vs_real.py), all tests or the NAMES
# Examples:  FR3_SCENE=scene_fric_gravcomp_v2s.xml ./fr3 up mujoco      then      tools/sim_replay.sh run _v2s
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
case "${1:-}" in
  run)     shift; exec python3 tools/sim_replay.py --suffix "${1:?suffix like _v2s}" "${@:2}";;
  compare) shift
    [ $# -ge 1 ] || { echo "usage: $0 compare SUFFIX [SUFFIX ...]"; exit 2; }
    D=data/logs/_cmp_replay; rm -rf "$D"; mkdir -p "$D"
    for f in data/logs/PreNov26/*_real_2026111[79]* data/logs/PreNov19/*_real_2026111[79]*; do [ -e "$f" ] && ln -sf "$(realpath "$f")" "$D/"; done
    for f in data/logs/*_sim_* data/logs/Replay_*/*_sim_*; do [ -e "$f" ] && [ -f "$f" ] && ln -sf "$(realpath "$f")" "$D/"; done
    for f in data/logs/PreNov26/*_v2e_sim_*; do [ -e "$f" ] && ln -sf "$(realpath "$f")" "$D/"; done
    for s in "$@"; do echo "=============== suffix $s"; FR3_LOG_DIR="$D" python3 scripts/18_sim_vs_real.py "$s" ${NAMES:---all}; done
    rm -rf "$D";;
  *) sed -n 2,7p "$0"; exit 2;;
esac
