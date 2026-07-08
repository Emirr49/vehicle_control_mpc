function delta = mpc_controller_impl(e_y, e_psi, v, L, Q_mat, R_mat, Np, T_mpc, max_steer)
    % No extrinsic declarations needed anymore!
    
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
    Nx = 2; % Number of states
    Nu = 1; % Number of inputs
    
    Sx = zeros(Nx * Np, Nx);
    Su = zeros(Nx * Np, Nu * Np);
    
    % Fill prediction matrix Sx
    A_pow = A_d;
    Sx(1:Nx, :) = A_pow;
    for r = 2:Np
        A_pow = A_pow * A_d;
        row_idx = ((r-1)*Nx + 1):(r*Nx);
        Sx(row_idx, :) = A_pow;
    end
    
    % Fill prediction matrix Su
    for c = 1:Np
        col_idx = ((c-1)*Nu + 1):(c*Nu);
        row_idx_start = ((c-1)*Nx + 1):(c*Nx);
        Su(row_idx_start, col_idx) = B_d;
        
        A_accum = B_d;
        for r = (c+1):Np
            A_accum = A_d * A_accum;
            row_idx = ((r-1)*Nx + 1):(r*Nx);
            Su(row_idx, col_idx) = A_accum;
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
    H = 0.5 * (H + H'); % Symmetry enforcement
    
    % 6. Input Constraints
    lb = -max_steer;
    ub =  max_steer;
    
    % 7. Native Embedded QP Solver (Projected Gradient Descent)
    % Fixed iteration count ensures deterministic execution time
    U = zeros(Nu * Np, 1); 
    max_iters = 50; 
    
    % Compute conservative step size based on Gerschgorin bound / trace of H
    L_lip = sum(sum(abs(H))); 
    if L_lip > 0
        alpha = 1.0 / L_lip;
    else
        alpha = 0.1;
    end
    
    % Descent loop
    for iter = 1:max_iters
        grad = H * U + F;
        U = U - alpha * grad;
        
        % Project onto box constraints [-max_steer, max_steer]
        for k = 1:(Nu * Np)
            if U(k) < lb
                U(k) = lb;
            elseif U(k) > ub
                U(k) = ub;
            end
        end
    end
    
    % Receding Horizon Principle
    delta = U(1);
end