#!/usr/bin/env bash
# check_heat.sh -- regression test of scripts/19_heat_cycle.py. Run it after ANY change to that script, to lab_config.py (HEAT_GUARD, LIMITS["heat"]),
# or to the pit-stop logic.
#   ./fr3 up mujoco          (second terminal, nothing else on that domain)
#   tools/check_heat.sh            # dry runs + sim runs, about 6 minutes
#   tools/check_heat.sh --full     # also run 1 whole protocol at 0.05 time scale (another ~4 minutes)
# Prints PASS/FAIL per check, exit code 1 if any failed. Writes data/logs/chk_heat_*_events.csv.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
FULL=0; [ "${1:-}" = "--full" ] && FULL=1
FAIL=0
LOG=$(mktemp); exec > >(tee "$LOG") 2>&1     # every PASS/FAIL line is kept: FAIL lines printed by the python blocks count too
ok()  { echo "PASS  $1"; }
bad() { echo "FAIL  $1  ($2)"; FAIL=1; }
newest() { ls -t data/logs/chk_heat_$1_sim_*_events.csv 2>/dev/null | head -1; }
count() { python3 - "$1" "$2" <<'E'
import csv, sys
rows = [r for r in csv.reader(l for l in open(sys.argv[1]) if not l.startswith('#'))][1:]
print(sum(1 for r in rows if r[4] == sys.argv[2]))
E
}
home() { ./fr3 run sim 08 --yes >/dev/null 2>&1; }

echo "--- 1. arguments that must be refused (dry run, no robot)"
for a in "--time-scale 0" "--accel 2" "--lin-speed 0.5" "--k-pos 2000" "--k-rot 100" "--seg-min 0" "--seg-min 200 --seg-max 100" "--pause-s -1" \
         "--guard-speed-fraction 2" "--profile nope" "--protocol run3" "--pattern nothing" "--protocol run1 --pattern mix" "--guard-lead-mm 5" "--guard-lead-mm 150" "--profile heat --pattern mix_wide --accel 2"; do
  out=$(./fr3 run fake 19 $a --dry-run 2>&1); rc=$?
  if [ $rc -ne 0 ] && ! grep -q Traceback <<<"$out"; then ok "refuses: $a"; else bad "refuses: $a" "rc=$rc"; fi
done

echo "--- 2. dry runs of the protocols and patterns (schedule, limits, reach)"
for a in "--protocol run1" "--protocol run2" "--pattern mix" "--pattern xy_fig8" "--pattern yz_fig8" "--pattern mix_wide" "--pattern mix_wide --profile heat_hard --lin-speed 0.4 --accel 1.0"; do
  out=$(./fr3 run fake 19 $a --dry-run --check-reach 2>&1); rc=$?
  if [ $rc -eq 0 ] && grep -q "No problems found" <<<"$out" && ! grep -q Traceback <<<"$out"; then ok "dry run + reach: $a"; else bad "dry run: $a" "rc=$rc"; fi
done
out=$(./fr3 run fake 19 --pattern xy_fig8 --dry-run 2>&1)
if grep -q "xy_fig8\*" <<<"$out"; then ok "figure-8 speed is lowered to stay under max_accel"; else bad "figure-8 speed lowered" "no * in the table"; fi

echo "--- 3. closed stdin in enter mode: stops at the first pit-stop, exit 0"
home; ./fr3 run sim 19 --pattern xy_circle --segments 3 --seg-min 6 --seg-max 6 --pause-s 3 --events --name chk_heat_eof < /dev/null >/dev/null 2>&1; rc=$?
f=$(newest eof)
if [ $rc -eq 0 ] && [ "$(count "$f" pitstop_stop)" = "1" ] && grep -q "stdin closed" "$f"; then ok "closed stdin stops safely"; else bad "closed stdin" "rc=$rc"; fi

echo "--- 4. enter mode with typed input: a stray Enter before the pit-stop is ignored, Enter inside it continues, q stops (about 100 s)"
home; ( sleep 20; echo; sleep 32; echo; sleep 43; echo q ) | ./fr3 run sim 19 --pattern xy_circle --segments 5 --seg-min 6 --seg-max 6 --pause-s 3 --events --name chk_heat_ent >/dev/null 2>&1; rc=$?
f=$(newest ent)
python3 - "$f" "$rc" <<'E'
import csv, sys
rows = [r for r in csv.reader(l for l in open(sys.argv[1]) if not l.startswith('#'))][1:]
ends = [r for r in rows if r[4] == 'pitstop_end']; stops = [r for r in rows if r[4] == 'pitstop_stop']
held = float(ends[0][5].split('held ')[1].split(' s')[0]) if ends else 0
print("PASS  stray Enter ignored, Enter inside the pit-stop continues (held %.0f s), q stops" % held if (len(ends) == 1 and held > 20 and len(stops) == 1 and sys.argv[2] == '0')
      else f"FAIL  enter mode  (ends {len(ends)}, stops {len(stops)}, held {held}, rc {sys.argv[2]})")
E

echo "--- 4b. typed temperatures at pit-stops: a wrong line is refused and asked again, a good one is stored (with '-' = not read), Enter alone skips (about 110 s)"
home; ( sleep 45; echo "1 2 3"; sleep 3; echo "30.5 31 29 28 27.5 26 -"; sleep 45; echo; sleep 30; echo q ) | ./fr3 run sim 19 --pattern xy_circle --segments 5 --seg-min 6 --seg-max 6 --pause-s 3 --events --name chk_heat_tmp >/dev/null 2>&1; rc=$?
f=$(ls -t data/logs/chk_heat_tmp_sim_*_temps.csv 2>/dev/null | head -1); e=$(newest tmp)
python3 - "$f" "$e" "$rc" <<'E'
import csv, sys
t = list(csv.reader(open(sys.argv[1]))) if sys.argv[1] else []
ev = [r for r in csv.reader(l for l in open(sys.argv[2]) if not l.startswith('#'))][1:]
ok = (len(t) == 2 and t[1][5:] == ['30.5', '31', '29', '28', '27.5', '26', ''] and any(r[4] == 'temps_skipped' for r in ev) and sys.argv[3] == '0')
print("PASS  temperatures: wrong line refused, good line stored (- = empty), Enter skips" if ok else f"FAIL  temperatures  (rows {len(t)}, rc {sys.argv[3]})")
E

echo "--- 5. guard trip: exit code 2, GUARD_TRIP event, the arm stays where it is"
home; ./fr3 run sim 19 --pattern twin_A --segments 2 --seg-min 20 --seg-max 20 --pit-stop auto --pause-s 2 --guard-speed-fraction 0.15 --events --name chk_heat_trip >/dev/null 2>&1; rc=$?
f=$(newest trip)
if [ $rc -eq 2 ] && [ "$(count "$f" GUARD_TRIP)" = "1" ]; then ok "guard trip: rc 2 and an event"; else bad "guard trip" "rc=$rc"; fi
a=$(./fr3 run sim 00 2>&1 | grep "TCP position"); sleep 3; b=$(./fr3 run sim 00 2>&1 | grep "TCP position")
python3 - "$a" "$b" <<'E2'
import re, sys
n = lambda t: [float(x) for x in re.findall(r"-?\d+\.\d+", t)][:3]
a, b = n(sys.argv[1]), n(sys.argv[2])
moved = max(abs(x - y) for x, y in zip(a, b)) * 1000 if len(a) == 3 and len(b) == 3 else None
print("PASS  arm holds after the trip (moved %.2f mm in 3 s)" % moved if moved is not None and moved < 1.0 else f"FAIL  arm holds after the trip  ({sys.argv[1]} / {sys.argv[2]})")
E2

echo "--- 6. run 2 at time scale 0.05, automatic pit-stops (about 100 s)"
home; ./fr3 run sim 19 --protocol run2 --time-scale 0.05 --pit-stop auto --pause-s 3 --events --name chk_heat_r2 >/dev/null 2>&1; rc=$?
f=$(newest r2)
if [ $rc -eq 0 ] && [ "$(count "$f" pitstop_end)" = "8" ] && [ "$(count "$f" protocol_end)" = "1" ] && [ "$(count "$f" GUARD_TRIP)" = "0" ]; then ok "run 2: 8 pit-stops, protocol end, no trip"; else bad "run 2" "rc=$rc pit-stops=$(count "$f" pitstop_end)"; fi
python3 - "$f" <<'E'
import csv, sys
rows = [r for r in csv.reader(l for l in open(sys.argv[1]) if not l.startswith('#'))][1:]
d = [r[5] for r in rows if r[4] == 'dwell']
print("PASS  dwells 1 s at VP1 and 4 s at VP3" if d and all(('1 s' in x) if 'VP1' in x else ('4 s' in x) for x in d) else f"FAIL  dwells {d[:4]}")
print("PASS  every event row complete" if all(len(r) == 6 for r in rows) else "FAIL  event rows")
E

if [ $FULL -eq 1 ]; then
  echo "--- 7. run 1 whole, time scale 0.05, automatic pit-stops"
  home; ./fr3 run sim 19 --protocol run1 --time-scale 0.05 --pit-stop auto --pause-s 3 --events --name chk_heat_r1 >/dev/null 2>&1; rc=$?
  f=$(newest r1)
  if [ $rc -eq 0 ] && [ "$(count "$f" cue)" = "17" ] && [ "$(count "$f" GUARD_TRIP)" = "0" ]; then ok "run 1: 17 IR cues, no trip"; else bad "run 1" "rc=$rc cues=$(count "$f" cue)"; fi
fi

sleep 1; grep -q "^FAIL" "$LOG" && FAIL=1
rm -f data/logs/chk_heat_*      # the test files are not kept
echo; [ $FAIL -eq 0 ] && echo "ALL PASS" || { echo "SOME CHECKS FAILED"; exit 1; }
