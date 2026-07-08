function delta = mpc_controller_impl(e_y, e_psi, v, L, Q_mat, R_mat, Np, T_mpc, max_steer)
    % 1. Define Continuous State-Space Matrices online based on current velocity
    A_c = [0, v;
           0, 0];
    B_c = [0; 
           v/L];
       
    % 2. Discretize using Forward Euler: A_d = I + A_c*Ts, B_d = B_c*Ts
    I = eye(2);
    A_d = I + A_c * T_mpc;
    B_d = B_c * T_mpc;
    
    % Current State vector
    x0 = [e_y; e_psi];
    
    % 3. Batch Predict formulation: X = Sx * x0 + Su * U
    % To keep code efficient and dynamic for simulation:
    Nx = 2; % Number of states
    Nu = 1; % Number of inputs
    
    Sx = zeros(Nx * Np, Nx);
    Su = zeros(Nx * Np, Nu * Np);
    
    % Fill prediction matrices
    A_pow = A_d;
    Sx(1:Nx, :) = A_pow;
    for r = 2:Np
        A_pow = A_pow * A_d;
        row_idx = ((r-1)*Nx + 1):(r*Nx);
        Sx(row_idx, :) = A_pow;
    end
    
    for r = 1:Np
        row_idx = ((r-1)*Nx + 1):(r*Nx);
        for c = 1:r
            col_idx = ((c-1)*Nu + 1):(c*Nu);
            Su(row_idx, col_idx) = (A_d^(r-c)) * B_d;
        end
    end
    
    % 4. Multi-Horizon Weighting Matrices
    Q_bar = zeros(Nx * Np, Nx * Np);
    R_bar = zeros(Nu * Np, Nu * Np);
    for i = 1:Np
        idx_x = ((i-1)*Nx + 1):(i*Nx);
        idx_u = ((i-1)*Nu + 1):(i*Nu);
        Q_bar(idx_x, idx_x) = Q_mat;
        R_bar(idx_u, idx_u) = R_mat;
    end
    
    % 5. Construct Quadratic Programming Matrices: 0.5 * U'*H*U + F'*U
    H = Su' * Q_bar * Su + R_bar;
    F = Su' * Q_bar * Sx * x0;
    
    % Enforce symmetric matrix for solver stability
    H = 0.5 * (H + H');
    
    % 6. Input Constraints: -max_steer <= delta <= max_steer
    lb = -max_steer * ones(Nu * Np, 1);
    ub =  max_steer * ones(Nu * Np, 1);
    
    % 7. Solve Optimization Problem
    % Using standard quadprog options configured for code generation
    options = optimoptions('quadprog', 'Display', 'off', 'Algorithm', 'active-set');
    
    % Initialize guess
    u_initial = zeros(Nu * Np, 1);
    
    [U, ~, exitflag] = quadprog(H, F, [], [], [], [], lb, ub, u_initial, options);
    
    % Fallback mechanism if optimization fails to converge
    if exitflag >= 0
        delta = U(1); % Apply the first control input step (Receding Horizon Principle)
    else
        delta = 0.0;  % Safe fallback
    end
end