# pid-motor-sim

A small, dependency-light **PID control simulator** for a 3-DOF robotic arm.
Each joint is a simulated DC motor; the toolkit lets you visualize step
responses, auto-tune gains with the **Ziegler-Nichols** method, and sweep the
gain space to find well-behaved configurations.

## Motivation

This is a **public simulation analog** of the control theory behind the
multi-joint motor API built at UT Austin's Human-Centered Robotics Lab
(HCRL) and the **LiteWing** drone flight controller. Those systems run PID
loops on real embedded hardware at a fixed loop rate; here the same control
laws (PID with anti-windup and derivative-on-measurement, plus
Ziegler-Nichols tuning) are exercised against a **simulated** second-order
motor model so the ideas can be explored in the open.

> **No proprietary lab hardware, firmware, or data is used.** Everything here
> is a numerical simulation defined entirely by the code in `sim/`.

## The math

### Plant — DC motor as a second-order system

Each joint is modelled as a rotational second-order system relating control
input $u$ to angular position $\theta$:

$$J\,\ddot{\theta} + B\,\dot{\theta} = K\,u$$

where $J$ is the moment of inertia, $B$ the viscous damping, and $K$ the
torque/command gain. Rearranging for angular acceleration and integrating
with forward Euler at a fixed step $dt$ (default **1 ms**, matching a 1 kHz
embedded loop):

$$\ddot{\theta} = \frac{K\,u - B\,\dot{\theta}}{J}$$

In transfer-function form (position output per command input):

$$\frac{\Theta(s)}{U(s)} = \frac{K}{s\,(J\,s + B)}$$

Note the free $s$ in the denominator — the position loop is a **type-1**
system, so it has zero steady-state error to a step even under pure
proportional control.

### Controller — PID

The parallel-form PID control law:

$$u(t) = K_p\,e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{d}{dt}e(t)$$

with two practical refinements used on real hardware:

- **Anti-windup:** the integral accumulator is clamped to a configurable
  limit so it cannot grow unbounded while the actuator saturates.
- **Derivative on measurement:** the derivative term acts on
  $-\dfrac{d}{dt}\,\theta_\text{meas}$ rather than $\dfrac{d}{dt}e$, which
  eliminates the *derivative kick* spike when the setpoint steps.

### Tuning — Ziegler-Nichols (closed-loop)

Disable $I$ and $D$, then raise $K_p$ until the loop sustains oscillation.
That gain is the ultimate gain $K_u$ and the oscillation period is $T_u$.
The classic ZN gains are then:

$$K_p = 0.6\,K_u, \qquad K_i = \frac{2 K_p}{T_u}, \qquad K_d = \frac{K_p\,T_u}{8}$$

A pure second-order plant with positive damping is unconditionally stable
under P control, so on its own it never reaches a stability boundary. Real
embedded loops have actuation/sensing latency, so the tuner includes a small
**transport delay** (default 4 ms); that delay is what produces a finite
$K_u$ and makes the ZN procedure physically meaningful.

## Control loop (block diagram)

```
   setpoint r        e            u            u_delayed         θ
   ──────────►(+)───────► [ PID ] ───► [ τ delay ] ───► [ Motor plant ] ──┬──►
               ▲ −                                      J θ̈ + B θ̇ = K u  │
               │                                                          │
               └──────────────────────  measured θ  ◄─────────────────────┘
```

## Repository layout

```
pid-motor-sim/
├── sim/
│   ├── plant.py            # second-order DC-motor model, 3-DOF arm
│   ├── pid.py              # PID with anti-windup + derivative-on-measurement
│   ├── ziegler_nichols.py  # automated Ku/Tu search + ZN gains
│   └── simulate.py         # step-response sim + performance metrics
├── visualize.py            # 4-panel step response per joint
├── tune.py                 # ZN auto-tune + before/after comparison
├── benchmark.py            # gain sweep -> CSV + top-5 ranking
├── requirements.txt
└── plots/                  # generated figures + sweep_results.csv
```

The 3-DOF arm uses these nominal per-joint parameters (shoulder carries the
most inertia, wrist the least):

| Joint    |   J    |   B   |   K  |
|----------|-------:|------:|-----:|
| shoulder | 0.0500 | 0.220 | 1.20 |
| elbow    | 0.0200 | 0.150 | 1.00 |
| wrist    | 0.0060 | 0.080 | 0.80 |

## Install

```bash
pip install -r requirements.txt
```

(`numpy`, `matplotlib`, `tqdm` — no hardware or heavy ML dependencies.)

## Run

```bash
# 1. Step-response visualization for all joints  ->  plots/step_response.png
python visualize.py
#    or a single joint with custom gains:
python visualize.py --joint elbow --kp 30 --ki 90 --kd 1.5

# 2. Ziegler-Nichols auto-tune + before/after  ->  plots/zn_comparison.png
python tune.py --joint elbow

# 3. Gain sweep  ->  plots/sweep_results.csv  (+ top-5 printed)
python benchmark.py --joint elbow
```

## Results

All numbers below are produced by running the scripts as shown (CPU, default
parameters, 1 ms step, 4 ms transport delay).

### Step response with hand-picked default gains (`visualize.py`)

| Joint    | Rise time (s) | Settling time (s) | Overshoot % | Steady-state error |
|----------|--------------:|------------------:|------------:|-------------------:|
| shoulder | 0.0640        | 0.7260            | 13.98       | 0.00022            |
| elbow    | 0.0690        | 0.7400            | 11.69       | 0.00022            |
| wrist    | 0.0580        | 0.6240            | 10.90       | 0.00007            |

### Ziegler-Nichols suggested gains (`tune.py`)

| Joint    |  Ku  | Tu (s) |   Kp  |    Ki   |   Kd   |
|----------|-----:|-------:|------:|--------:|-------:|
| shoulder | 46.0 | 0.1897 | 27.60 | 290.93  | 0.6546 |
| elbow    | 38.0 | 0.1449 | 22.80 | 314.60  | 0.4131 |
| wrist    | 25.5 | 0.1088 | 15.30 | 281.13  | 0.2082 |

For the **elbow**, ZN tuning vs an untuned P-only controller (`Kp = 0.2·Ku`):

| Metric            | P-only (untuned) | ZN-tuned PID |
|-------------------|-----------------:|-------------:|
| Rise time (s)     | 0.0590           | 0.0320       |
| Settling time (s) | 1.3130           | 0.8940       |
| Overshoot %       | 61.39            | 80.27        |
| Steady-state err  | 0.0024           | 0.0001       |

Classic Ziegler-Nichols is deliberately aggressive: it cuts rise and
settling time and drives steady-state error to near zero, but at the cost of
large overshoot (~80% here). This is the well-known characteristic of the
classic ZN table, which favors disturbance rejection over a smooth step
response — a good starting point that is typically de-tuned afterward.

### Gain sweep — top 5 by settling time, elbow (`benchmark.py`)

80 configurations swept over `Kp ∈ {10,20,30,40,60}`, `Ki ∈ {0,40,80,120}`,
`Kd ∈ {0,0.5,1,2}`. Because the plant is type-1, PD configurations
(`Ki = 0`) already achieve zero steady-state error and the fastest settling:

|   Kp |  Ki |  Kd | Rise (s) | Settle (s) | Overshoot % | SS error |
|-----:|----:|----:|---------:|-----------:|------------:|---------:|
| 60.0 | 0.0 | 2.0 | 0.0560   | 0.1060     | 0.00        | 0.00000  |
| 40.0 | 0.0 | 1.0 | 0.0370   | 0.1190     | 8.40        | 0.00000  |
| 30.0 | 0.0 | 1.0 | 0.0510   | 0.1300     | 2.76        | 0.00000  |
| 60.0 | 0.0 | 1.0 | 0.0250   | 0.1360     | 20.18       | 0.00000  |
| 20.0 | 0.0 | 1.0 | 0.0870   | 0.1520     | 0.00        | 0.00000  |

Full results are written to [`plots/sweep_results.csv`](plots/sweep_results.csv).

### Plots

Step response (position / error / control / phase portrait) for all joints:

![step response](plots/step_response.png)

Ziegler-Nichols before/after for the elbow joint:

![ZN comparison](plots/zn_comparison.png)

## Notes

- Everything is deterministic; rerunning reproduces the tables and figures.
- The transport delay in the tuner and simulator models embedded actuation
  latency and is the reason a finite ultimate gain exists for these plants.
