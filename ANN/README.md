# ANN pseudo-sensor and fuzzy logic

**Author: Maya Kawssan**

While GPS is available, a small feed-forward neural network learns to predict the robot's position from IMU and odometer features. During a GPS outage, the network's prediction stands in for the missing GPS and is combined with the EKF-2 estimate. A fuzzy-logic system sets the weight between the two from the disagreement between the IMU and odometer speeds, which signals wheel slip.

| File | What it does |
|---|---|
| `RobotANN_Class.m` | the network |
| `buildANNInput.m` | builds the input features |
| `ann_training.m` | trains the network on the samples where GPS is available |
| `get_fuzzy_alpha.m` | fuzzy weight between the ANN and the EKF |
| `../KALMAN/ekf_ann_fusion.m` | combines the ANN and EKF-2 during outages, saves `results.mat` |

| X position error | Y position error |
|---|---|
| ![X error](../figs/ann_x_error.png) | ![Y error](../figs/ann_y_error.png) |

Needs the Deep Learning Toolbox. This part was not re-validated after the rework of the Kalman filters.
