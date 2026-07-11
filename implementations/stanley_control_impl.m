function delta = stanley_control_impl(x, y, psi, v, ref_map, lf, k, ks, max_steer)
    % 1. Project position to the Front Axle
    xf = x + lf * cos(psi);
    yf = y + lf * sin(psi);
    
    X_data = ref_map(1, :);
    Y_data = ref_map(2, :);
    Psi_data = ref_map(3, :);
    
    % 2. Find closest point on path relative to front axle
    dist_sq = (X_data - xf).^2 + (Y_data - yf).^2;
    [~, idx] = min(dist_sq);
    
    xf_ref   = X_data(idx);
    yf_ref   = Y_data(idx);
    psi_ref = Psi_data(idx);
    
    % 3. Calculate Front Axle Errors
    dx = xf - xf_ref;
    dy = yf - yf_ref;
    
    % Cross-track error (signed projection using front path normal)
    nx = -sin(psi_ref);
    ny = cos(psi_ref);
    ey_f = dx * nx + dy * ny;
    
    % Heading error
    e_psi = psi - psi_ref;
    e_psi = atan2(sin(e_psi), cos(e_psi)); % Normalize
    
    % 4. Stanley Control Law
    % Note the sign inversion on ey_f depending on convention: 
    % if vehicle is left of path (ey_f > 0), we want negative steer to turn right
    delta = -e_psi + atan((k * -ey_f) / (v + ks));
    
    % Apply physical constraints
    delta = max(min(delta, max_steer), -max_steer);
end