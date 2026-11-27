#!/usr/bin/env bash
# check_rec.sh -- regression test of `./fr3 rec` (tools/rec_introspection.py). Run it after ANY change to the recorder.
# Needs a running sim stack with a controller active:   ./fr3 up mujoco   (second terminal)   then   tools/check_rec.sh
# Takes about 1.5 minutes. Writes data/logs/chk_*_intro.csv. Prints PASS/FAIL per check, exit code 1 if any failed.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
MODE="${1:-mujoco}"; REC="./fr3 rec $MODE"; FAIL=0
LOG=$(mktemp); exec > >(tee "$LOG") 2>&1     # every PASS/FAIL line is kept: FAIL lines printed by the python blocks count too
ok()  { echo "PASS  $1"; }
bad() { echo "FAIL  $1  ($2)"; FAIL=1; }
newest() { ls -t data/logs/chk_$1_*_intro.csv 2>/dev/null | head -1; }
py() { python3 - "$@"; }

# 1. arguments that must be refused (non-zero exit, a readable message, no traceback)
for a in "--period" "--period abc" "--period nan" "--period -1" "--mean" "--mean --period 0" "--bogus" "--period 1 extra"; do
  out=$($REC chk_arg 2 $a 2>&1); rc=$?
  if [ $rc -ne 0 ] && ! grep -q Traceback <<<"$out"; then ok "refuses: $a"; else bad "refuses: $a" "rc=$rc"; fi
done

# 2. default: every 1 kHz sample, new column order
$REC chk_def 6 >/dev/null 2>&1
py "$(newest def)" <<'E'
import csv, sys
r = list(csv.reader(open(sys.argv[1]))); h, rows = r[0], r[1:]
want = ["t"] + [f"{k}{j}" for j in range(1, 8) for k in ("q", "dq", "tau_meas")] + ["x", "y", "z", "des_x", "des_y", "des_z", "ex", "ey", "ez", "roll", "pitch", "yaw", "des_roll", "des_pitch", "des_yaw", "e_roll", "e_pitch", "e_yaw"]
print("PASS  column order" if h[:len(want)] == want else f"FAIL  column order  ({h[:len(want)]})")
print("PASS  1 kHz rate" if 5600 <= len(rows) <= 6100 else f"FAIL  1 kHz rate  ({len(rows)} rows in 6 s)")
print("PASS  rows complete" if all(len(x) == len(h) for x in rows) else "FAIL  rows complete")
print("PASS  no pos_x/tgt_pos_x names, no stamp in front" if "pos_x" not in h and h[1] != "stamp" else "FAIL  names")
gc = ["safe_pos_x", "gate_state", "gate_trips", "gate_clips", "gate_lead_mm"]
gs = {x[h.index("gate_state")] for x in rows} if "gate_state" in h else set()   # NaN until the first status arrives (10 Hz), like the pose columns
print("PASS  gate columns (gate_state %s)" % sorted(gs) if all(c in h for c in gc) and (gs - {"nan"}) and gs <= {"0", "1", "2", "3", "nan"} else f"FAIL  gate columns  ({[c for c in gc if c not in h]}, gate_state {sorted(gs)[:5]})")
E

# 3. --period instantaneous on a 0.5 s grid, and a period longer than the run
$REC chk_p05 5 --period 0.5 >/dev/null 2>&1
py "$(newest p05)" <<'E'
import csv, sys
r = list(csv.reader(open(sys.argv[1]))); t = [float(x[0]) for x in r[1:]]
d = [b - a for a, b in zip(t, t[1:])]
print("PASS  --period 0.5 grid" if 9 <= len(t) <= 11 and all(abs(x - 0.5) < 0.003 for x in d) else f"FAIL  --period 0.5 grid  ({len(t)} rows, spacing {min(d):.4f}..{max(d):.4f})")
E
$REC chk_p30 4 --period 30 >/dev/null 2>&1
py "$(newest p30)" <<'E'
import csv, sys
n = len(list(csv.reader(open(sys.argv[1])))) - 1
print("PASS  period longer than the run: one row" if n == 1 else f"FAIL  period longer than the run  ({n} rows)")
E

# 4. --mean: window grid, sample counts, the summary columns, rms >= |mean|, Ctrl+C keeps the partial window
$REC chk_mean 10 --period 2 --mean >/dev/null 2>&1
py "$(newest mean)" <<'E'
import csv, sys
r = list(csv.reader(open(sys.argv[1]))); h, rows = r[0], r[1:]
i = {c: k for k, c in enumerate(h)}
need = [f"{p}{j}" for p in ("tau_rms", "tau_cmd_rms", "dq_absmean") for j in range(1, 8)] + ["n_samples"]
print("PASS  summary columns" if all(c in i for c in need) else "FAIL  summary columns")
t = [float(x[0]) for x in rows]; d = [b - a for a, b in zip(t, t[1:])]
print("PASS  window grid 2 s" if all(abs(x - 2.0) < 0.003 for x in d[:-1]) else f"FAIL  window grid  ({d})")
n = [int(x[i["n_samples"]]) for x in rows[:-1]]
print("PASS  samples per window ~2000" if all(1900 <= x <= 2001 for x in n) else f"FAIL  samples per window  ({n})")
bad = [(x[0], j) for x in rows for j in range(1, 8) if float(x[i[f"tau_rms{j}"]]) + 1e-6 < abs(float(x[i[f"tau_meas{j}"]]))]
print("PASS  tau_rms >= |mean tau|" if not bad else f"FAIL  tau_rms >= |mean tau|  ({bad[:3]})")
print("PASS  last partial window written" if len(rows) == 5 or len(rows) == 6 else f"FAIL  window count  ({len(rows)})")
E

# 5. interruption: SIGINT finalises the file (partial window written), SIGKILL keeps the flushed rows with a complete last line
( $REC chk_int 60 --period 2 --mean >/dev/null 2>&1 & ); sleep 7; ./fr3 exec $MODE pkill -INT -f "logs/chk_in[t]_" ; sleep 3
py "$(newest int)" <<'E'
import csv, sys
r = list(csv.reader(open(sys.argv[1]))); n = len(r) - 1
print("PASS  Ctrl+C keeps the rows and the partial window" if n >= 3 and all(len(x) == len(r[0]) for x in r) else f"FAIL  Ctrl+C  ({n} rows)")
E
( $REC chk_kill 60 >/dev/null 2>&1 & ); sleep 8; ./fr3 exec $MODE pkill -KILL -f "logs/chk_kil[l]_" ; sleep 1
py "$(newest kill)" <<'E'
import sys
lines = [l for l in open(sys.argv[1]).read().split("\n") if l]
h = lines[0].count(",")
print("PASS  kill -9 keeps rows" if len(lines) > 5000 else f"FAIL  kill -9 rows ({len(lines)})")
print("PASS  kill -9: last line complete" if lines[-1].count(",") == h else "WARN  kill -9: last line cut (readers must drop a last line with the wrong column count)")
E

sleep 1; grep -q "^FAIL" "$LOG" && FAIL=1
rm -f data/logs/chk_*_intro.csv      # the test files are not kept
echo; [ $FAIL -eq 0 ] && echo "ALL PASS" || { echo "SOME CHECKS FAILED"; exit 1; }
