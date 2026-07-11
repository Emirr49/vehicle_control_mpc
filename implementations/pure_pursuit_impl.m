function delta = pure_pursuit_impl(x, y, psi, v, ref_map, L, kv, Ld0, max_steer)
    % 1. Calculate dynamic look-ahead distance
    L_d = kv * v + Ld0;
    
    X_data = ref_map(1, :);
    Y_data = ref_map(2, :);
    
    % 2. Find the look-ahead point on the path
    % Search for the first point that is at least L_d away from the vehicle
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
    
    % 3. Calculate alpha (angle to target point in vehicle frame)
    dx = x_target - x;
    dy = y_target - y;
    
    % Target angle in global frame, then subtract vehicle yaw
    target_angle = atan2(dy, dx);
    alpha = target_angle - psi;
    alpha = atan2(sin(alpha), cos(alpha)); % Normalize
    
    % 4. Pure Pursuit Control Law
    delta = atan2(2 * L * sin(alpha), L_d);
    
    % Apply physical constraints
    delta = max(min(delta, max_steer), -max_steer);
end