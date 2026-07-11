function state_dot = kinematic_bicycle_impl(u, states, lf, lr)
    % Unpack Inputs
    delta = u(1); % Steering angle (rad)
    a     = u(2); % Acceleration (m/s^2)
    
    % Unpack States
    % x   = states(1);
    % y   = states(2);
    psi = states(3); % Heading (rad)
    v   = states(4); % Velocity (m/s)
    
    % Slip angle beta calculation
    beta = atan((lr / (lf + lr)) * tan(delta));
    
    % Kinematic equations of motion
    x_dot   = v * cos(psi + beta);
    y_dot   = v * sin(psi + beta);
    psi_dot = (v / lr) * sin(beta);
    v_dot   = a;
    
    % Pack state derivatives
    state_dot = [x_dot; y_dot; psi_dot; v_dot];
end