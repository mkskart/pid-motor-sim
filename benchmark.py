"""Grid-sweep PID gains and rank configurations by step-response metrics.

Sweeps Kp / Ki / Kd over a grid for a selected joint, records rise time,
settling time, overshoot %, and steady-state error for each configuration,
writes the full table to plots/sweep_results.csv, and prints the top 5
configurations by settling time.

Usage:
    python benchmark.py --joint elbow
"""

import argparse
import csv
import os

from tqdm import tqdm

from sim.plant import make_arm
from sim.simulate import make_pid_for, run_step_response, step_metrics

PLOTS_DIR = "plots"


def main():
    parser = argparse.ArgumentParser(description="PID gain sweep benchmark.")
    parser.add_argument("--joint", type=str, default="elbow",
                        choices=["shoulder", "elbow", "wrist"])
    parser.add_argument("--setpoint", type=float, default=1.0)
    parser.add_argument("--sim_time", type=float, default=2.0)
    args = parser.parse_args()

    arm = make_arm()
    plant = arm[args.joint]

    kp_grid = [10.0, 20.0, 30.0, 40.0, 60.0]
    ki_grid = [0.0, 40.0, 80.0, 120.0]
    kd_grid = [0.0, 0.5, 1.0, 2.0]

    rows = []
    combos = [(kp, ki, kd) for kp in kp_grid for ki in ki_grid for kd in kd_grid]
    for kp, ki, kd in tqdm(combos, desc="sweep"):
        pid = make_pid_for(plant, kp, ki, kd)
        res = run_step_response(plant, pid, args.setpoint, args.sim_time)
        m = step_metrics(res["t"], res["theta"], args.setpoint)
        rows.append({
            "Kp": kp, "Ki": ki, "Kd": kd,
            "rise_time": round(m["rise_time"], 5),
            "settling_time": round(m["settling_time"], 5),
            "overshoot_pct": round(m["overshoot_pct"], 4),
            "steady_error": round(m["steady_error"], 6),
        })

    os.makedirs(PLOTS_DIR, exist_ok=True)
    csv_path = os.path.join(PLOTS_DIR, "sweep_results.csv")
    fieldnames = ["Kp", "Ki", "Kd", "rise_time", "settling_time", "overshoot_pct", "steady_error"]
    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nSwept {len(rows)} configs (joint={args.joint}) -> {csv_path}")

    # Rank by settling time, considering only configs that reach steady state
    # (finite settling time and small steady-state error).
    valid = [r for r in rows
             if r["settling_time"] not in (float("inf"),) and r["steady_error"] < 0.05]
    valid.sort(key=lambda r: (r["settling_time"], r["overshoot_pct"]))
    top = valid[:5]

    print(f"\nTop 5 configs by settling time (joint={args.joint}):")
    print("-" * 78)
    print(f"{'Kp':>6}{'Ki':>7}{'Kd':>6}{'rise(s)':>10}{'settle(s)':>12}"
          f"{'overshoot%':>13}{'ss_err':>11}")
    print("-" * 78)
    for r in top:
        print(f"{r['Kp']:>6.1f}{r['Ki']:>7.1f}{r['Kd']:>6.1f}{r['rise_time']:>10.4f}"
              f"{r['settling_time']:>12.4f}{r['overshoot_pct']:>13.2f}{r['steady_error']:>11.5f}")
    print("-" * 78)


if __name__ == "__main__":
    main()
