function delta = pn_guidance_impl(x, y, psi, v, ref_map, L, N, kv, Ld0, max_steer)
    % 1. Calculate dynamic look-ahead distance to pick our target point
    L_d = kv * v + Ld0;
    
    X_data = ref_map(1, :);
    Y_data = ref_map(2, :);
    
    % 2. Find target point on path (same look-ahead logic as Pure Pursuit)
    dist = sqrt((X_data - x).^2 + (Y_data - y).^2);
    [~, idx_closest] = min(dist);
    
    idx_target = idx_closest;
    for i = idx_closest:length(dist)
        if dist(i) >= L_d
            idx_target = i;
            break;
        end
    end
    
    x_target = X_data(idx_target);
    y_target = Y_data(idx_target);
    
    % 3. Line of Sight (LOS) Calculation
    dx = x_target - x;
    dy = y_target - y;
    lambda = atan2(dy, dx); % LOS angle in global frame
    
    % 4. Estimate LOS Rate (d_lambda / dt)
    % For a path-following vehicle, the change in LOS angle is driven by 
    % the vehicle moving forward relative to the path curvature.
    % We approximate the LOS rate analytically using the closing geometry:
    % Look-ahead point heading angle relative to vehicle
    alpha = lambda - psi; 
    
    % LOS rate approximation based on relative cross-velocity components
    % highly effective for discrete ground-vehicle tracking loops
    cross_velocity = v * sin(alpha);
    dot_lambda = cross_velocity / max(L_d, 0.1); 
    
    % 5. Command Yaw Rate using PN Guidance Law
    psi_dot_cmd = N * dot_lambda;
    
    % 6. Translate requested turn rate to steering angle delta
    % psi_dot = (v/L)*tan(delta) assuming small slip angles
    delta = atan2(L * psi_dot_cmd, v + 0.01); % added epsilon to avoid v->0 singularity
    
    % Apply physical constraints
    delta = max(min(delta, max_steer), -max_steer);
end