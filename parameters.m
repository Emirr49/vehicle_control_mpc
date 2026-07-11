%% Vehicle Control Project - Parameter Initialization
clear; clc;

%% 1. Simulation Settings
Ts = 0.001;          % Core simulation sample time (s)
T_mpc = 0.005;       % Controller sample time for later (s)

%% 2. Vehicle Geometry (Compact / Mid-size Sedan sedan baseline)
lf = 1.2;           % Distance from CG to front axle (m)
lr = 1.4;           % Distance from CG to rear axle (m)
L  = lf + lr;       % Total wheelbase (m)

%% 3. Physical Actuator Limits
max_steer = deg2rad(30);   % Maximum steering angle (rad)
max_accel = 3.0;           % Maximum acceleration (m/s^2)
max_decel = -5.0;          % Maximum deceleration/braking (m/s^2)

%% 4. Initial Conditions (Stored in a structure for Simulink)
init.x     = 0.0;    % Initial X position (m)
init.y     = 0.0;    % Initial Y position (m)
init.psi   = 0.0;    % Initial heading angle yaw (rad)
init.v     = 10.0;   % Initial longitudinal velocity (m/s) (~36 km/h)

%% Phase 3: Geometric Controller Parameters
% Pure Pursuit Gains
Gains.pp_kv  = 0.1;    % Look-ahead velocity gain (s)
Gains.pp_Ld0 = 2.0;    % Minimum look-ahead distance (m)

% Stanley Gains
Gains.stanley_k = 1.5; % Cross-track error gain
Gains.stanley_ks = 0.1; % Softening constant for low-speed stability

% Proportional Navigation (PN) Gains
Gains.pn_N   = 4.0;    % Navigation constant (dimensionless, typically 3.0 - 5.0)
Gains.pn_kv  = 0.1;    % Look-ahead velocity gain for target selection (s)
Gains.pn_Ld0 = 2.0;    % Minimum baseline look-ahead distance (m)

%% Phase 4: Model Predictive Control Parameters
T_mpc = 0.05;       % MPC Controller Sample Time (s)
Np = 20;            % Prediction Horizon (looks 1.0 second ahead)
Nc = 5;             % Control Horizon

% Cost Function Weights
% Objective: J = sum( x'*Q*x + u'*R*u + delta_u'*Rd*delta_u )
Q_ey   = 5.0;       % Penalty for cross-track error
Q_epsi = 10.0;      % Penalty for heading error (keep it aligned)
R_st   = 1.0;       % Penalty on absolute steering angle magnitude
Rd_st  = 10.0;      % Penalty on steering rate (smoothness weight)

% Pack into matrices
MPC_Gains.Q = diag([Q_ey, Q_epsi]);
MPC_Gains.R = R_st;
MPC_Gains.Rd = Rd_st;
MPC_Gains.Np = Np;
MPC_Gains.Nc = Nc;
MPC_Gains.T_mpc = T_mpc;

stopTime = 30;
acceleration.time = [0; stopTime];
acceleration.signals.values = [0; 0];
acceleration.signals.dimensions = 1;

Ctrl_Sel = 1;
ref_sel = 1; % 1: s curve, 2: straight line, 3: single lane change, 4: circular arc
mod_sel = 1; % 1: controller development mode (constant block inputs), 2: test mode (from workspace block inputs)


disp('Project parameters loaded successfully!');