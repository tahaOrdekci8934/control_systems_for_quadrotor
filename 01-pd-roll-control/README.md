# PD Control of a Quadrotor Roll Axis

This project models the roll axis of a quadrotor in MATLAB and compares
proportional (P) and proportional-derivative (PD) control. It then designs
PD gains directly from performance specifications and verifies them in
simulation.

## 1. Model

Rotation about the roll axis follows Newton's second law for rotation:

    J · φ̈ = τ

where `J` is the roll moment of inertia, `φ` is the roll angle and `τ` is
the control torque. There is almost no natural damping, so the plant is a
**double integrator**:

    G(s) = 1 / (J·s²)

## 2. Analysis: P vs PD

Parameters: `J = 0.01 kg·m²`, `Kp = 1`, `Kd = 0.1`

| Controller | Closed-loop poles | Overshoot | Settling time (2%) |
|---|---|---|---|
| P | ±10i | never settles | — |
| PD, derivative on error | −5 ± 8.66i | 29.8% | 0.75 s |
| PD, derivative on gyro | −5 ± 8.66i | 16.3% | 0.81 s |

- **P only:** the poles are purely imaginary, so the system oscillates
  around the reference forever (zero damping).
- **PD:** the derivative term adds damping. The real part of the poles
  (−5) sets how fast the oscillation decays; the imaginary part (8.66)
  sets the oscillation frequency.

### Same poles, different overshoot

Both PD versions have identical poles, but different numerators:

    Derivative on error: T(s) = (Kd·s + Kp) / (J·s² + Kd·s + Kp)
    Derivative on gyro:  T(s) =        Kp   / (J·s² + Kd·s + Kp)

The standard second-order formula

    %OS = exp(−π·ζ / √(1 − ζ²)) · 100

assumes a constant numerator and predicts 16.3%, which matches the gyro
version exactly. Taking the derivative of the error adds a **zero** at
s = −Kp/Kd, which makes the response peak earlier and higher (29.8%).

**In short:** poles set how fast the system settles; zeros shape the peak.
This is also why flight controllers usually take the derivative term from
the gyro measurement instead of the error signal.

![P vs PD comparison](figures/P_vs_PD.png)

## 3. Design: gains from specifications

Instead of choosing gains and checking the result, the problem is reversed:
pick the desired behaviour, then compute the gains.

Specs: `J = 0.02 kg·m²`, settling time `Ts = 1 s`, damping ratio `ζ = 0.8`

1. Decay rate: `σ = 4 / Ts = 4`
2. Natural frequency: `ωn = σ / ζ = 5 rad/s`
3. Match the closed-loop denominator to the standard form:

       J·s² + Kd·s + Kp   ↔   s² + 2ζωn·s + ωn²

       Kp = J · ωn²        = 0.5
       Kd = 2 · ζ · ωn · J = 0.16

| Quantity | Predicted | Simulated |
|---|---|---|
| Poles | −4 ± 3i | −4 ± 3i |
| Overshoot | 1.5% | 1.52% |
| Settling time | ≤ 1 s | 0.75 s |

The settling time is shorter than 1 s because `Ts = 4/σ` is a conservative
estimate based on the decay envelope. With only 1.5% overshoot, the
response stays inside the 2% band once it first reaches it.

![PD design response](figures/PD_design.png)

## Limitations

- **No integral action.** With a constant disturbance torque d (for example
  an off-centre payload or steady wind), the closed loop settles at a
  non-zero error of d/Kp. PD cannot remove it; this is the motivation for
  PI/PID.
- **Noise amplification.** The derivative term amplifies high-frequency
  sensor noise. Real implementations filter it (or use the gyro directly,
  which already measures the rate).
- **Derivative kick.** Taking the derivative of the error produces a
  torque spike when the reference steps. Taking it from the measurement
  avoids this.
- **Idealised model.** The simulation ignores motor dynamics, actuator
  saturation, time delay and discrete-time sampling. All of these reduce
  the achievable bandwidth and stability margins.
- **Single axis, linear.** Roll is treated in isolation around hover.
  Coupling between axes and large-angle nonlinearities are not modelled.

  
## Next steps

- PI and PID control (removing steady-state error)
- Cascaded inner (rate) and outer (angle) loops
- Full quadrotor model and simulation

