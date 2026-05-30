"""Automated Ziegler-Nichols tuning.

The classic ZN closed-loop method:

  1. Disable the I and D terms (P-only control).
  2. Increase the proportional gain Kp until the loop exhibits sustained
     oscillation. That gain is the *ultimate gain* Ku, and the period of
     the oscillation is the *ultimate period* Tu.
  3. Compute PID gains from the standard ZN table:
        Kp = 0.6 * Ku
        Ki = 2 * Kp / Tu
        Kd = Kp * Tu / 8

A pure second-order motor (J·θ'' + B·θ' = K·u) with positive damping is
unconditionally stable under P control, so on its own it never reaches a
stability boundary. Real embedded loops, however, have actuation/sensing
latency. We therefore include a small transport delay (default 4 ms) in
the tuning loop; this delay is what gives rise to a finite Ku and makes
the ZN procedure physically meaningful.
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class ZNResult:
    Ku: float
    Tu: float
    Kp: float
    Ki: float
    Kd: float
    converged: bool


def _simulate_p_loop(plant, Kp, setpoint, n_steps, delay_steps):
    """Closed-loop step response under P-only control with a transport delay."""
    plant.reset()
    delay_buf = [0.0] * delay_steps
    theta = np.empty(n_steps)
    for k in range(n_steps):
        e = setpoint - plant.theta
        u = Kp * e
        if delay_steps > 0:
            delay_buf.append(u)
            u_applied = delay_buf.pop(0)
        else:
            u_applied = u
        plant.step(u_applied)
        theta[k] = plant.theta
    return theta


def _find_peaks(x):
    """Indices of strict local maxima."""
    return np.where((x[1:-1] > x[:-2]) & (x[1:-1] > x[2:]))[0] + 1


def _oscillation_metrics(theta, setpoint, dt):
    """Return (amplitude_ratio, period) for the latter half of the signal.

    amplitude_ratio = (last peak deviation) / (first peak deviation) measured
    over the second half of the run:
        < 1  -> oscillation decaying  (stable, Kp too low)
        ~ 1  -> sustained             (marginal -> Ku)
        > 1  -> oscillation growing   (unstable, Kp too high)
    period is the mean peak-to-peak spacing (s), or None if too few peaks.
    """
    half = len(theta) // 2
    seg = theta[half:]
    peaks = _find_peaks(seg)
    if len(peaks) < 2:
        return 0.0, None
    dev = np.abs(seg[peaks] - setpoint)
    if dev[0] < 1e-9:
        return 0.0, None
    ratio = dev[-1] / dev[0]
    period = float(np.mean(np.diff(peaks)) * dt)
    return float(ratio), period


def tune(
    plant,
    setpoint=1.0,
    kp_start=0.5,
    kp_step=0.5,
    kp_max=400.0,
    delay_s=0.004,
    sim_time=6.0,
    ratio_threshold=0.98,
):
    """Run Ziegler-Nichols tuning on a single plant.

    Increments Kp until the closed-loop oscillation stops decaying
    (amplitude ratio >= ratio_threshold), marking the ultimate gain Ku.

    Returns a ZNResult with the suggested PID gains.
    """
    dt = plant.dt
    n_steps = int(sim_time / dt)
    delay_steps = int(round(delay_s / dt))

    Ku, Tu = None, None
    kp = kp_start
    while kp <= kp_max:
        theta = _simulate_p_loop(plant, kp, setpoint, n_steps, delay_steps)
        ratio, period = _oscillation_metrics(theta, setpoint, dt)
        if period is not None and ratio >= ratio_threshold:
            Ku, Tu = kp, period
            break
        kp += kp_step

    if Ku is None or Tu is None or Tu <= 0:
        return ZNResult(Ku=float("nan"), Tu=float("nan"),
                        Kp=plant.K, Ki=0.0, Kd=0.0, converged=False)

    Kp = 0.6 * Ku
    Ki = 2.0 * Kp / Tu
    Kd = Kp * Tu / 8.0
    return ZNResult(Ku=Ku, Tu=Tu, Kp=Kp, Ki=Ki, Kd=Kd, converged=True)
