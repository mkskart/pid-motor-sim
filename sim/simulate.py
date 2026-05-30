"""Closed-loop step-response simulation and step-performance metrics."""

import numpy as np

from .pid import PID


def run_step_response(plant, pid, setpoint=1.0, sim_time=3.0, delay_s=0.004):
    """Simulate a PID-controlled step response.

    Includes the same small actuation transport delay used during tuning so
    that the simulated behaviour is consistent across the toolkit.

    Returns dict of numpy arrays: t, theta, error, control.
    """
    dt = plant.dt
    n = int(sim_time / dt)
    delay_steps = int(round(delay_s / dt))
    delay_buf = [0.0] * delay_steps

    plant.reset()
    pid.reset()

    t = np.arange(n) * dt
    theta = np.empty(n)
    error = np.empty(n)
    control = np.empty(n)

    for k in range(n):
        meas = plant.theta
        u = pid.step(setpoint, meas)
        if delay_steps > 0:
            delay_buf.append(u)
            u_applied = delay_buf.pop(0)
        else:
            u_applied = u
        plant.step(u_applied)
        theta[k] = plant.theta
        error[k] = setpoint - plant.theta
        control[k] = u

    return {"t": t, "theta": theta, "error": error, "control": control}


def step_metrics(t, theta, setpoint, settle_tol=0.02):
    """Compute standard step-response performance metrics.

    Returns dict with:
        rise_time     : time to go from 10% to 90% of setpoint (s)
        settling_time : time after which |error| stays within settle_tol band (s)
        overshoot_pct : percent overshoot beyond setpoint
        steady_error  : |setpoint - final value| (mean of last 5% of samples)
    """
    sp = setpoint
    n = len(theta)
    final = float(np.mean(theta[max(0, int(0.95 * n)):]))

    # Rise time: 10% -> 90% of setpoint
    rise_time = float("nan")
    if sp != 0:
        lo, hi = 0.1 * sp, 0.9 * sp
        idx_lo = np.argmax(theta >= lo) if np.any(theta >= lo) else None
        idx_hi = np.argmax(theta >= hi) if np.any(theta >= hi) else None
        if idx_lo is not None and idx_hi is not None and idx_hi >= idx_lo:
            rise_time = float(t[idx_hi] - t[idx_lo])

    # Overshoot
    peak = float(np.max(theta))
    overshoot_pct = float(max(0.0, (peak - sp) / abs(sp) * 100.0)) if sp != 0 else 0.0

    # Settling time: last time the response leaves the +/- tol band
    band = settle_tol * abs(sp)
    outside = np.abs(theta - sp) > band
    if np.any(outside):
        last_out = np.nonzero(outside)[0][-1]
        settling_time = float(t[last_out]) if last_out < n - 1 else float("inf")
    else:
        settling_time = 0.0

    steady_error = float(abs(sp - final))

    return {
        "rise_time": rise_time,
        "settling_time": settling_time,
        "overshoot_pct": overshoot_pct,
        "steady_error": steady_error,
    }


def make_pid_for(plant, Kp, Ki, Kd, integ_limit=10.0):
    """Convenience constructor matching a plant's dt."""
    return PID(Kp=Kp, Ki=Ki, Kd=Kd, dt=plant.dt, integ_limit=integ_limit)
