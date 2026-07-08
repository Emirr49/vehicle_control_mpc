function [x_ref, y_ref, psi_ref, idx_closest] = reference_generator_impl(x_curr, y_curr, ref_map)
    % ref_map is a 3xN matrix: [X; Y; Psi] from the workspace
    
    X_data = ref_map(1, :);
    Y_data = ref_map(2, :);
    Psi_data = ref_map(3, :);
    
    % Compute squared distance from current position to all waypoints
    dist_sq = (X_data - x_curr).^2 + (Y_data - y_curr).^2;
    
    % Find the index of the closest waypoint
    [~, idx_closest] = min(dist_sq);
    
    % Extract reference states
    x_ref   = X_data(idx_closest);
    y_ref   = Y_data(idx_closest);
    psi_ref = Psi_data(idx_closest);
end