"""Run Ziegler-Nichols auto-tuning on a joint and compare before/after.

Finds the ultimate gain/period via the ZN closed-loop method, computes the
suggested PID gains, then plots the step response with a baseline P-only
controller against the ZN-tuned PID controller.

Usage:
    python tune.py --joint elbow
"""

import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from sim.plant import make_arm  # noqa: E402
from sim.simulate import make_pid_for, run_step_response, step_metrics  # noqa: E402
from sim.ziegler_nichols import tune  # noqa: E402

PLOTS_DIR = "plots"


def main():
    parser = argparse.ArgumentParser(description="Ziegler-Nichols auto-tuning.")
    parser.add_argument("--joint", type=str, default="elbow",
                        choices=["shoulder", "elbow", "wrist"])
    parser.add_argument("--setpoint", type=float, default=1.0)
    parser.add_argument("--sim_time", type=float, default=2.0)
    args = parser.parse_args()

    arm = make_arm()
    plant = arm[args.joint]

    zn = tune(plant, setpoint=args.setpoint)
    print(f"\nZiegler-Nichols tuning for joint: {args.joint}")
    print("-" * 44)
    print(f"{'quantity':<22}{'value':>20}")
    print("-" * 44)
    print(f"{'ultimate gain Ku':<22}{zn.Ku:>20.4f}")
    print(f"{'ultimate period Tu (s)':<22}{zn.Tu:>20.4f}")
    print(f"{'suggested Kp':<22}{zn.Kp:>20.4f}")
    print(f"{'suggested Ki':<22}{zn.Ki:>20.4f}")
    print(f"{'suggested Kd':<22}{zn.Kd:>20.4f}")
    print("-" * 44)
    if not zn.converged:
        print("WARNING: tuning did not converge to sustained oscillation.")
        return

    # Baseline: P-only controller at a modest fraction of Ku (untuned).
    base_kp = 0.2 * zn.Ku
    base_pid = make_pid_for(plant, base_kp, 0.0, 0.0)
    base = run_step_response(plant, base_pid, args.setpoint, args.sim_time)
    base_m = step_metrics(base["t"], base["theta"], args.setpoint)

    # ZN-tuned PID.
    zn_pid = make_pid_for(plant, zn.Kp, zn.Ki, zn.Kd)
    tuned = run_step_response(plant, zn_pid, args.setpoint, args.sim_time)
    tuned_m = step_metrics(tuned["t"], tuned["theta"], args.setpoint)

    print(f"\n{'metric':<16}{'P-only (untuned)':>20}{'ZN-tuned PID':>16}")
    print("-" * 52)
    for key, label in [("rise_time", "rise time (s)"), ("settling_time", "settle time (s)"),
                       ("overshoot_pct", "overshoot %"), ("steady_error", "ss error")]:
        print(f"{label:<16}{base_m[key]:>20.4f}{tuned_m[key]:>16.4f}")
    print("-" * 52)

    fig, ax = plt.subplots(figsize=(9, 5))
    ax.plot(base["t"], base["theta"], label=f"P-only (Kp={base_kp:.1f})", color="tab:gray")
    ax.plot(tuned["t"], tuned["theta"],
            label=f"ZN PID (Kp={zn.Kp:.1f}, Ki={zn.Ki:.1f}, Kd={zn.Kd:.2f})", color="tab:blue")
    ax.axhline(args.setpoint, color="black", ls=":", alpha=0.6, label="setpoint")
    ax.set_title(f"Ziegler-Nichols tuning — {args.joint}")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("θ (rad)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()

    os.makedirs(PLOTS_DIR, exist_ok=True)
    out = os.path.join(PLOTS_DIR, "zn_comparison.png")
    fig.savefig(out, dpi=120)
    print(f"\nSaved ZN comparison -> {out}")


if __name__ == "__main__":
    main()
