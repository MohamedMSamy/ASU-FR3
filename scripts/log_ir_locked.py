#!/usr/bin/env python3
"""log_ir_locked.py  --  timed IR temperature logger for the brakes-locked phases (cold baseline, cool-down).

No ROS, no dependencies (Linux or Windows). Counts down, beeps when it is time to read T_amb and J1..J7, and writes
one row per sweep. Run it on the same PC as the ROS recording, so `wall` is the same Unix clock as `stamp` in the torque CSVs.

  python3 scripts/log_ir_locked.py --out temps_phase0_cold.csv --phase P0_locked_cold --interval 180 --count 2
  python3 scripts/log_ir_locked.py --out temps_phase3_cooldown.csv --phase P3_locked_cooldown --interval 180 --count 10
  python3 scripts/log_ir_locked.py --out test_locked.csv --interval 10 --count 3      # quick test
"""

import argparse
import csv
import os
import sys
import time


def alert_beep():
    """Play an audible beep on Windows or Linux terminals."""
    try:
        import winsound
        winsound.Beep(1000, 350)
        winsound.Beep(1400, 350)
    except Exception:
        sys.stdout.write("\a\a")
        sys.stdout.flush()


def countdown(target_wall, sweep_num, total_sweeps):
    """Show a live in-place countdown until target_wall."""
    while True:
        rem = target_wall - time.time()
        if rem <= 0:
            break
        mins, secs = divmod(int(rem + 0.99), 60)
        sys.stdout.write(
            f"\r[Waiting] Next sweep #{sweep_num}/{total_sweeps} in {mins:02d}:{secs:02d} ... (Ctrl+C to stop) "
        )
        sys.stdout.flush()
        time.sleep(min(0.5, rem))
    sys.stdout.write("\r" + " " * 78 + "\r")
    sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(
        description="Timed standalone IR temperature logger for FR3 locked phases (no ROS2/FCI needed)."
    )
    parser.add_argument(
        "--out",
        default=f"locked_temps_{time.strftime('%Y%m%d_%H%M%S')}.csv",
        help="Output CSV filename (saved in current folder unless full path is given).",
    )
    parser.add_argument(
        "--phase",
        default="P3_locked_cooldown",
        help="Phase label stored in the CSV (e.g. P0_locked_cold or P3_locked_cooldown).",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=180.0,
        help="Seconds between sweeps (default: 180 s = 3 min).",
    )
    parser.add_argument(
        "--count",
        type=int,
        default=10,
        help="Total number of sweeps to log (default: 10 sweeps = 27 min at 3-min interval).",
    )
    parser.add_argument(
        "--wait-first",
        action="store_true",
        help="Wait one full interval BEFORE sweep #1 (useful right after locking brakes for cool-down).",
    )
    args = parser.parse_args()

    out_path = os.path.abspath(args.out)
    file_exists = os.path.isfile(out_path)
    f = open(out_path, "a", newline="")
    writer = csv.writer(f)

    if not file_exists:
        writer.writerow([
            "reading", "wall", "ros_stamp", "protocol_s", "phase",
            "T_amb", "T1_C", "T2_C", "T3_C", "T4_C", "T5_C", "T6_C", "T7_C"
        ])
        f.flush()

    print("=================================================================")
    print("  FR3 STANDALONE TIMED IR LOGGER (NO ROS2 / NO FCI REQUIRED)")
    print("=================================================================")
    print(f"  CSV output file : {out_path}")
    print(f"  Phase label     : {args.phase}")
    print(f"  Sweep interval  : {args.interval:.0f} s ({args.interval/60:.1f} min)")
    print(f"  Total sweeps    : {args.count}")
    print("  Input format    : 8 numbers separated by spaces -> T_amb T1 T2 T3 T4 T5 T6 T7")
    print("=================================================================\n")

    t_start = time.time()
    logged = 0

    try:
        for k in range(1, args.count + 1):
            # Target time for sweep k
            offset_k = (k * args.interval) if args.wait_first else ((k - 1) * args.interval)
            target_wall = t_start + offset_k

            if target_wall > time.time():
                countdown(target_wall, k, args.count)

            alert_beep()
            wall_ts = time.time()
            prot_s = wall_ts - t_start
            ts_str = time.strftime("%H:%M:%S", time.localtime(wall_ts))

            print(f"\n>>> SWEEP #{k}/{args.count} NOW!  Clock: {ts_str}  (wall={wall_ts:.3f}, elapsed={prot_s/60:.1f} min)")
            print("    Scan matte room reference (T_amb), then J1 -> J7 with the IR gun.")

            while True:
                raw = input("    Enter 8 temps [T_amb T1 T2 T3 T4 T5 T6 T7] (or 'q' to finish): ").strip()
                if raw.lower() == "q":
                    raise KeyboardInterrupt
                parts = raw.replace(",", " ").split()
                if len(parts) != 8:
                    print(f"    [!] Expected 8 numbers, got {len(parts)}. Example: 26.2 29.1 33.4 33.6 35.2 33.0 33.4 33.5")
                    continue
                try:
                    vals = [float(x) for x in parts]
                    break
                except ValueError:
                    print("    [!] Invalid number detected. Please re-enter the 8 numbers.")

            logged += 1
            writer.writerow([
                logged, f"{wall_ts:.3f}", f"{wall_ts:.3f}", f"{prot_s:.1f}", args.phase
            ] + [f"{v:.2f}" for v in vals])
            f.flush()
            print(f"    [SAVED] Row #{logged} written to {out_path}\n")

    except KeyboardInterrupt:
        print("\n[Stopped early by user.]")
    finally:
        f.close()
        print("=================================================================")
        print(f"  Finished! Logged {logged} sweep(s).")
        print(f"  Your CSV file is saved here:\n    {out_path}")
        print("=================================================================")


if __name__ == "__main__":
    main()
