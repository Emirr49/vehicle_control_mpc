# Vehicle Lateral Control Benchmark

A MATLAB/Simulink project that simulates a vehicle driving an S-curve lane-change path and compares four different lateral (steering) controllers head-to-head.

## What's being compared

The vehicle follows the same 200 m path (a straight section, a 4 m lane shift, then straight again) once under each controller:

- **MPC** – Model Predictive Control. Looks ahead and plans steering over a short future horizon.
- **Pure Pursuit** – Steers toward a look-ahead point on the path.
- **Stanley** – Corrects based on both position error and heading error.
- **PN (Proportional Navigation)** – A guidance-style controller borrowed from missile/aircraft tracking.

## Project files

| File | Purpose |
|---|---|
| `vehicle_mpc.slx` | The Simulink model — vehicle dynamics + all four controllers, switchable via `Ctrl_Sel` |
| `parameters.m` | Vehicle, controller, and simulation settings |
| `path.m` | Builds the S-curve reference path |
| `*_impl.m` | Each controller's actual steering logic |
| `run_evaluation.m` | Runs all four controllers back-to-back and produces the results below |

## How to run it

Open MATLAB in this folder and run:

```
run_evaluation
```

This will:
1. Simulate the vehicle under each of the 4 controllers on the same path
2. Print a results table comparing them
3. Generate and save a comparison chart
4. Save all logged data to `evaluation_results.mat` for later digging

## Results

![Controller comparison](scripts/evaluation_comparison.png)

- **Top:** the path each controller actually drove, against the reference (dashed).
- **Middle:** how far off the path each controller drifted over time.
- **Bottom:** how hard each controller was turning the wheel over time.

### At a glance

| Controller | Tracking accuracy | Steering smoothness | Notes |
|---|---|---|---|
| MPC | Very good | **Smoothest by far** | Plans ahead, avoids sudden corrections |
| Pure Pursuit | Good | Moderate | Simple and effective |
| Stanley | **Best tracking** | Good | Tightest to the path |
| PN | Weakest tracking | Choppiest | Most aggressive, noticeable steering chatter |

Full numeric results (max/average tracking error, steering smoothness, compute time) are printed to the console each run and saved in `evaluation_results.mat`.
