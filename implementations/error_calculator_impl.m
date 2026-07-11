function [e_y, e_psi] = error_calculator_impl(x, y, psi, x_ref, y_ref, psi_ref)
    % 1. Calculate Signed Cross-Track Error (e_y)
    dx = x - x_ref;
    dy = y - y_ref;
    
    % Normal vector to the path heading
    nx = -sin(psi_ref);
    ny = cos(psi_ref);
    
    % Project car distance vector onto the path normal vector
    e_y = dx * nx + dy * ny;
    
    % 2. Calculate Heading Error (e_psi)
    e_psi = psi - psi_ref;
    
    % Normalize heading error to keep it strictly between [-pi, pi]
    e_psi = atan2(sin(e_psi), cos(e_psi));
end