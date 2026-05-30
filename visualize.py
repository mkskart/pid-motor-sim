"""Visualize PID step-response tracking for the 3-DOF arm.

Simulates each joint (or one selected joint) tracking a step setpoint and
produces a 4-panel figure per joint: position, error, control output, and
phase portrait (position vs. velocity).

Usage:
    python visualize.py                          # all joints, default gains
    python visualize.py --joint elbow --kp 30 --ki 80 --kd 1.5
"""

import argparse
import os

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from sim.plant import make_arm  # noqa: E402
from sim.simulate import make_pid_for, run_step_response, step_metrics  # noqa: E402

PLOTS_DIR = "plots"

# Reasonable hand-picked default gains per joint (used when CLI gains omitted).
DEFAULT_GAINS = {
    "shoulder": dict(kp=40.0, ki=120.0, kd=2.0),
    "elbow":    dict(kp=30.0, ki=90.0, kd=1.5),
    "wrist":    dict(kp=20.0, ki=70.0, kd=0.8),
}


def simulate_joint(name, plant, gains, setpoint, sim_time):
    pid = make_pid_for(plant, gains["kp"], gains["ki"], gains["kd"])
    res = run_step_response(plant, pid, setpoint=setpoint, sim_time=sim_time)
    metrics = step_metrics(res["t"], res["theta"], setpoint)
    return res, metrics


def plot_joint(ax_row, name, res, setpoint, dt):
    t = res["t"]
    # velocity for phase portrait
    omega = np.gradient(res["theta"], dt)

    ax_pos, ax_err, ax_ctrl, ax_phase = ax_row
    ax_pos.plot(t, res["theta"], color="tab:blue")
    ax_pos.axhline(setpoint, color="black", ls=":", alpha=0.6)
    ax_pos.set_title(f"{name}: position")
    ax_pos.set_ylabel("θ (rad)")
    ax_pos.grid(True, alpha=0.3)

    ax_err.plot(t, res["error"], color="tab:red")
    ax_err.axhline(0, color="black", ls=":", alpha=0.6)
    ax_err.set_title("error")
    ax_err.set_ylabel("e (rad)")
    ax_err.grid(True, alpha=0.3)

    ax_ctrl.plot(t, res["control"], color="tab:green")
    ax_ctrl.set_title("control output")
    ax_ctrl.set_ylabel("u")
    ax_ctrl.set_xlabel("time (s)")
    ax_ctrl.grid(True, alpha=0.3)

    ax_phase.plot(res["theta"], omega, color="tab:purple", lw=0.8)
    ax_phase.set_title("phase portrait")
    ax_phase.set_xlabel("θ (rad)")
    ax_phase.set_ylabel("ω (rad/s)")
    ax_phase.grid(True, alpha=0.3)


def main():
    parser = argparse.ArgumentParser(description="Visualize PID step response.")
    parser.add_argument("--joint", type=str, default="all",
                        choices=["all", "shoulder", "elbow", "wrist"])
    parser.add_argument("--kp", type=float, default=None)
    parser.add_argument("--ki", type=float, default=None)
    parser.add_argument("--kd", type=float, default=None)
    parser.add_argument("--setpoint", type=float, default=1.0)
    parser.add_argument("--sim_time", type=float, default=2.0)
    args = parser.parse_args()

    arm = make_arm()
    if args.joint == "all":
        joints = list(arm.keys())
    else:
        joints = [args.joint]

    fig, axes = plt.subplots(len(joints), 4, figsize=(16, 3.4 * len(joints)))
    if len(joints) == 1:
        axes = axes[None, :]

    print(f"{'joint':<10}{'rise(s)':>10}{'settle(s)':>12}{'overshoot%':>12}{'ss_err':>10}")
    print("-" * 54)
    for i, name in enumerate(joints):
        # Per-joint gains: CLI overrides only if all three provided, else defaults.
        if args.kp is not None and args.ki is not None and args.kd is not None:
            gains = dict(kp=args.kp, ki=args.ki, kd=args.kd)
        else:
            gains = DEFAULT_GAINS[name]
        res, metrics = simulate_joint(name, arm[name], gains, args.setpoint, args.sim_time)
        plot_joint(axes[i], name, res, args.setpoint, arm[name].dt)
        print(f"{name:<10}{metrics['rise_time']:>10.4f}{metrics['settling_time']:>12.4f}"
              f"{metrics['overshoot_pct']:>12.2f}{metrics['steady_error']:>10.5f}")

    fig.suptitle("3-DOF arm — PID step response", fontsize=14)
    fig.tight_layout(rect=[0, 0, 1, 0.98])

    os.makedirs(PLOTS_DIR, exist_ok=True)
    out = os.path.join(PLOTS_DIR, "step_response.png")
    fig.savefig(out, dpi=110)
    print(f"\nSaved step response -> {out}")


if __name__ == "__main__":
    main()
