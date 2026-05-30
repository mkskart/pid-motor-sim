"""Simulated DC motor plant for a 3-DOF arm.

Each joint is modelled as a second-order rotational system:

    J * d²θ/dt²  +  B * dθ/dt  =  K * u

where
    θ  : angular position (rad)
    J  : moment of inertia (kg·m²)
    B  : viscous damping coefficient (N·m·s/rad)
    K  : torque/voltage gain (N·m per unit command)
    u  : control input (motor command)

We integrate with explicit (forward) Euler at a fixed time step `dt`,
defaulting to 1 ms to match a typical embedded control-loop rate.
"""

from dataclasses import dataclass


@dataclass
class MotorPlant:
    """Single-joint second-order DC-motor plant."""

    J: float = 0.01   # inertia
    B: float = 0.10   # damping
    K: float = 1.00   # gain
    dt: float = 0.001  # integration step (s) — 1 kHz loop

    theta: float = 0.0   # position state (rad)
    omega: float = 0.0   # velocity state (rad/s)

    def reset(self, theta=0.0, omega=0.0):
        self.theta = theta
        self.omega = omega

    def step(self, u):
        """Advance the plant one time step under control input `u`.

        From  J*θ'' + B*θ' = K*u  we get the angular acceleration
            α = (K*u - B*ω) / J
        then integrate velocity and position with forward Euler.
        """
        alpha = (self.K * u - self.B * self.omega) / self.J
        self.omega += alpha * self.dt
        self.theta += self.omega * self.dt
        return self.theta


# Nominal per-joint parameters for a 3-DOF arm. The shoulder carries the
# most inertia, the wrist the least — a coarse but physically sensible
# ordering for a serial manipulator.
ARM_JOINTS = {
    "shoulder": dict(J=0.0500, B=0.220, K=1.20),
    "elbow":    dict(J=0.0200, B=0.150, K=1.00),
    "wrist":    dict(J=0.0060, B=0.080, K=0.80),
}


def make_arm(dt=0.001):
    """Construct three independent plant instances for the 3-DOF arm."""
    return {name: MotorPlant(dt=dt, **params) for name, params in ARM_JOINTS.items()}
