# Kalman filters and fusion

Two Extended Kalman Filters, each fusing GPS with one dead-reckoning source, and a covariance-weighted fusion of the two. All three are plain MATLAB scripts with no toolbox needed. They also run in GNU Octave.

| File | What it does | Output |
|---|---|---|
| `ekf_gps_ins.m` | **EKF-1**: GPS + accelerometer + gyroscope, with a nonholonomic constraint | `kf1_output.mat` |
| `ekf_gps_odo.m` | **EKF-2**: GPS + wheel odometer | `kf2_output.mat` |
| `ekf_fusion.m` | covariance-weighted fusion of EKF-1 and EKF-2 | `fusion_output.mat` |
| `kf_input.mat` | logged CoppeliaSim run (500 s, two GPS outages) | |

Run them in this order: the fusion loads the outputs of both filters.

**Derivations by hand** (models, Jacobians and noise covariances):
[robot model](../docs/robot_model.pdf) ·
[EKF-1: GPS + IMU](../docs/EKF1_GPS_IMU_derivation.pdf) ·
[EKF-2: GPS + odometer](../docs/EKF2_GPS_odometer_derivation.pdf)

## The filters at a glance

| | EKF-1 (GPS + IMU) | EKF-2 (GPS + odometer) |
|---|---|---|
| State x | [pₓ, p_y, vₓ, v_y, θ] (5 states, world frame) | [pₓ, p_y, θ] (3 states) |
| Input u | [a_bx, a_by, r]: body acceleration and gyro yaw rate (3 inputs) | [v, ω]: wheel speed and yaw rate (2 inputs) |
| Measurement y | GPS [pₓ, p_y] (2), plus a lateral-speed pseudo-measurement (1) | GPS [pₓ, p_y] (2) |
| Jacobians | A is 5×5, B is 5×3, C is 2×5, H is 1×5 | A is 3×3, B is 3×2, C is 2×3 |
| Noise | Vu = diag(σ_acc², σ_acc², σ_gyr²), V2 = σ_gps² I | Vu = diag(σ_v², σ_ω²), V2 = σ_gps² I |

Both filters use the same loop: **correct** with the GPS only when `gps_available` is true, then **predict** the next step. Every update uses the **Joseph form**, P⁺ = (I − KC)P(I − KC)ᵀ + KVKᵀ, which keeps P symmetric and positive definite.

## EKF-1: GPS + IMU

**Motion model.** The body-frame acceleration is rotated into the world frame and integrated, assuming it is constant over one step:

```
a_w      = R(θ)·a_b
p(t+1)   = p(t) + v(t)·dt + ½·a_w·dt²
v(t+1)   = v(t) + a_w·dt
θ(t+1)   = θ(t) + r·dt
```

with R(θ) = [cos θ, −sin θ; sin θ, cos θ].

**Jacobians.** The model is nonlinear only through θ. The one derivative needed is ∂(R(θ)a_b)/∂θ = [−a_wy, a_wx]ᵀ: differentiating a rotation turns the vector by 90°.

```
A = [1 0 dt 0  −½dt²·a_wy        B = [½dt²·R(θ)   0
     0 1 0  dt  ½dt²·a_wx             dt·R(θ)     0
     0 0 1  0  −dt·a_wy               0   0       dt]
     0 0 0  1   dt·a_wx
     0 0 0  0   1        ]
```

The left 4×4 block of A is the constant-velocity model. The last column says that a heading error rotates the acceleration the wrong way, so velocity and position drift sideways.

**Nonholonomic constraint.** A wheeled robot does not slide sideways. The lateral body speed is h(x) = −sin θ·vₓ + cos θ·v_y, and it is "measured" as 0 at every step, also during GPS outages:

```
H = [0, 0, −sin θ, cos θ, −cos θ·vₓ − sin θ·v_y],   σ_nh = 0.05 m/s
```

The last entry of H is minus the forward speed, so while the robot moves this update also corrects the heading. This is what keeps EKF-1 accurate through the outages.

**Sensor signs.** The logged accelerometer axes are flipped (`Sigma = −I`), and the gyroscope is used as logged (+r). The script ends with a check that integrates the gyro alone: after 500 s the heading is 0.017 rad from the truth with +r, and 265 rad off with −r.

## EKF-2: GPS + odometer

**Motion model (unicycle):**

```
pₓ(t+1) = pₓ + v·cos θ·dt
p_y(t+1) = p_y + v·sin θ·dt
θ(t+1)   = θ + ω·dt

A = [1 0 −v·sin θ·dt        B = [cos θ·dt  0
     0 1  v·cos θ·dt             sin θ·dt  0
     0 0  1         ]            0         dt]
```

The third column of A turns a heading error into a sideways position error, which is why odometry drifts during an outage. The prediction from t to t+1 uses the odometer sample t+1, because the encoders report the motion done over that interval.

## Fusion

The paper combines the two estimates as x_c = α₁x₁ + α₂x₂ with fixed α₁ + α₂ = 1. Here the scalar weights are replaced by matrices computed at every step from the filters' position covariances:

```
P_c = (P₁⁻¹ + P₂⁻¹)⁻¹,   W₁ = P_c·P₁⁻¹,   W₂ = P_c·P₂⁻¹,   x_c = W₁·x₁ + W₂·x₂
```

W₁ + W₂ = I, so this is still Eq. (2) of the paper. The filter that is more certain gets more weight, and the ground truth is never used to choose the weights.

| Circle | Figure-eight |
|---|---|
| ![Fusion weights, circle](../figs/fusion_weights.png) | ![Fusion weights, figure-eight](../figs/fusion_weights_eight.png) |

## Noise settings

| Symbol | Value | Source |
|---|---|---|
| σ_gps | 0.3162 m | paper, Sec. 4.2 (same as the simulation) |
| σ_acc | 0.05 m/s² | larger than the simulated 0.003 m/s², to cover the bias and the integration error |
| σ_gyr | 0.0107 rad/s | paper, Sec. 4.2 |
| σ_v | 0.3317 m/s | paper, Sec. 4.2 |
| σ_ω | 1 rad/s | large on purpose: the odometer yaw rate is affected by wheel slip |
| σ_nh | 0.05 m/s | small lateral slip allowed |

## Results

Same runs as in the main README.

| Estimate | Circle: whole run | Circle: outages | Figure-eight: whole run | Figure-eight: outages |
|---|:---:|:---:|:---:|:---:|
| Raw GPS (when available) | 0.447 m | – | – | – |
| EKF-1 | 0.143 m | 0.235 m | 0.120 m | 0.135 m |
| EKF-2 | 1.134 m | 2.409 m | 1.822 m | 2.350 m |
| Fusion | 0.133 m | 0.229 m | 0.120 m | 0.138 m |

RMSE is also computed after dropping the first N0 = 20 and 100 samples (filter start-up). The values barely change.

**Consistency checks**

- **NIS:** the mean normalized innovation squared, eᵀS⁻¹e, should be about 2 for a 2-D GPS measurement. It is 2.08 for EKF-1 and 1.98 for EKF-2, so the noise settings match the real errors.
- **±3σ:** for a consistent filter, about 99.7 % of the errors fall inside ±3√P. EKF-2 reaches 99.7–100 %. EKF-1 reaches about 97 %, so it is slightly overconfident. The bound grows during the outages (EKF-1 σₓ goes from 0.04 m to 0.16 m on average), as it should.

## Limitations

- Simulation only, with one run and one noise seed.
- The simulated IMU has no bias drift, so it is better than a real MEMS IMU. This is a big part of why the IMU filter beats the odometer here.
- Both filters use the same GPS, so their errors are correlated. The fusion formula assumes independent errors, so P_c is optimistic.

## Authors

Fatima Zouhour. The first version of the filters was written with Rawan El-Halabi.
