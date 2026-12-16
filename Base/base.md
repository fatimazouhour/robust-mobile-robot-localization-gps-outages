# Simulation and data logging

**Authors: Hussein Ghaddar, Fatima Zouhour**

`BaseMatlab.m` drives a Pioneer P3-DX in CoppeliaSim on a circular path, reads the ground truth, adds sensor noise, and saves everything to `../KALMAN/kf_input.mat`.

| Sensor | Signal | Noise (std) |
|---|---|---|
| GPS | position x, y, switched off during the outages | 0.3162 m |
| Accelerometer | body-frame ax, ay (bias removed at start-up) | 0.003 m/s² |
| Gyroscope | yaw rate r | 0.0107 rad/s |
| Wheel odometer | speed v and yaw rate ω from the encoders, with a 5 % chance per step of 20–50 % wheel slip | 0.3317 m/s |

Two paths, chosen with `TRAJ` in `BaseMatlab.m`: `'circle'` (500 s, GPS outages at 260–300 s and 400–470 s) and a figure-eight (any other value, 150 s, outages at 40–80 s and 95–145 s). dt = 0.05 s. The logged runs are `../KALMAN/kf_input_circle.mat` and `../KALMAN/kf_input_eight.mat`; set `DATA` in `../main.m` to choose one. Noise values from Section 4.2 of Yousuf & Kadri (2021). The random seed is fixed (`rng(0)`).

## Recording a new run

1. Install CoppeliaSim EDU and open `Base_CoppeliaSim.ttt`.
2. Copy `env.example` (next to `main.m`) to a new file named `.env`, and set `COPPELIASIM_ZMQ_DIR` to the ZeroMQ remote API client for MATLAB in your install: `<CoppeliaSim>/programming/zmqRemoteApi/clients/matlab`. Needs MATLAB R2023a or newer.
3. Set `RUN_SIM = true` in `../main.m` and run `main`, or run `BaseMatlab` directly. The new run overwrites `../KALMAN/kf_input.mat`.
