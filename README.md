# Lateral Vehicle Control Benchmark

MATLAB / Simulink

This is a lateral vehicle control benchmark. It compares Model Predictive Control (MPC) with three classical path tracking algorithms: Pure Pursuit, Stanley and Proportional Navigation (PN).

- A kinematic bicycle vehicle model, written in MATLAB, is the common simulation environment for all four controllers.
- The benchmarking framework evaluates each controller on four different reference trajectories, so their tracking behavior can be compared quantitatively.
- The linear MPC uses a QP solver based on gradient descent. It was chosen because its execution is deterministic, which suits embedded real-time applications.
