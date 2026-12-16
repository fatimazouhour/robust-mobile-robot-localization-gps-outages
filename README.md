# Robust Localization of a Mobile Robot During GPS Outages

A simulated Pioneer P3-DX robot in CoppeliaSim keeps localizing itself through long **GPS outages** by fusing GPS, an IMU (accelerometer + gyroscope) and wheel odometry. The outages are simulated by cutting the GPS signal for set time windows, as happens when a robot goes indoors or under cover. The method follows the multi-sensor fusion framework of Yousuf & Kadri (2021):

- two Extended Kalman Filters: **EKF-1** (GPS + IMU, with a nonholonomic constraint) and **EKF-2** (GPS + odometer);
- a **covariance-weighted fusion** of the two;
- an **ANN pseudo-sensor** with **fuzzy-logic** weighting during GPS loss.


## Results

Results of `main.m` on the two included runs, against the simulator's ground truth (Euclidean position RMSE in metres, dt = 0.05 s). Changing the noise settings or recording a new run changes these numbers.

**Circle** (`KALMAN/kf_input_circle.mat`): 500 s, GPS outages at **260–300 s (40 s)** and **400–470 s (70 s)**.

| Estimate | RMSE, whole run | RMSE during outages |
|---|:---:|:---:|
| Raw GPS (when available) | 0.447 | – |
| **EKF-1** GPS + IMU + nonholonomic constraint | **0.143** | **0.235** |
| EKF-2 GPS + odometer | 1.134 | 2.409 |
| **Covariance-weighted fusion** | **0.133** | **0.229** |

**Figure-eight** (`KALMAN/kf_input_eight.mat`): 150 s, GPS outages at **40–80 s (40 s)** and **95–145 s (50 s)**. Same filters and noise settings as the circle.

| Estimate | RMSE, whole run | RMSE during outages |
|---|:---:|:---:|
| **EKF-1** GPS + IMU + nonholonomic constraint | **0.120** | **0.135** |
| EKF-2 GPS + odometer | 1.822 | 2.350 |
| **Covariance-weighted fusion** | **0.120** | **0.138** |

- On both paths the odometer drifts by several metres during the outages, while the IMU filter with the nonholonomic constraint stays within about 0.25 m.
- The fusion weights come from the filters' own covariances, so during an outage they move almost entirely onto EKF-1 without any tuning.
- Both filters are consistent on the circle: the mean normalized innovation squared (NIS) is 2.08 for EKF-1 and 1.98 for EKF-2, against an expected value of 2.

| Circle | Figure-eight |
|---|---|
| ![Position error, circle](figs/position_error.png) | ![Position error, figure-eight](figs/position_error_eight.png) |

Details, equations and figures: [`KALMAN/README.md`](KALMAN/README.md).

## Pipeline

```
CoppeliaSim (Pioneer P3-DX)
      │  Base/BaseMatlab.m: ground truth + noisy GPS, IMU, odometer, wheel slip
      ▼
KALMAN/kf_input.mat
      ├── EKF-1: GPS + IMU + nonholonomic constraint     (ekf_gps_ins.m)
      ├── EKF-2: GPS + odometer                          (ekf_gps_odo.m)
      └── covariance-weighted fusion                     (ekf_fusion.m)
      ▼
ANN: ANN pseudo-sensor + fuzzy weighting during GPS outages
```

## Repository layout

```
main.m              runs the whole pipeline
Base/               CoppeliaSim scene and data logger          → Base/README.md
KALMAN/             EKF-1, EKF-2, fusion, logged data           → KALMAN/README.md
ANN/                ANN pseudo-sensor and fuzzy logic           → ANN/README.md
trainedANN.mat      trained network used by main.m
figs/               figures for the READMEs
docs/               hand derivations of the EKF models (PDF)
Sources and Images/ project diagram
```

## How to run

Requirements: MATLAB R2020b or newer. The ANN part needs the Deep Learning Toolbox. The Kalman part needs no toolbox and also runs in GNU Octave.

```matlab
>> main
```

`main.m` runs on the logged data in `KALMAN/`. To record a new run, set `RUN_SIM = true` in `main.m` and follow [`Base/README.md`](Base/README.md).

To run only the Kalman part:

```matlab
>> cd KALMAN
>> ekf_gps_ins, ekf_gps_odo, ekf_fusion
```

## Team and credits

| Part | Folder | Author |
|---|---|---|
| Simulation, sensor models, data logging | `Base/` | Hussein Ghaddar, Fatima Zouhour |
| Kalman filters and fusion | `KALMAN/` | Fatima Zouhour (first version with Rawan El-Halabi) |
| ANN pseudo-sensor and fuzzy logic | `ANN/` | Maya Kawssan |

## Reference

S. Yousuf and M. B. Kadri, "Information fusion of GPS, INS and odometer sensors for improving localization accuracy of mobile robots in indoor and outdoor applications," *Robotica*, 2021. [doi:10.1017/S0263574720000351](https://doi.org/10.1017/S0263574720000351)
