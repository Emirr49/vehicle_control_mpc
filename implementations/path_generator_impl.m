%% Phase 2: Reference Trajectory Parameters
function ref_map = path_generator_impl(ref_slct)
    if ref_slct == 1
        % Create a straight line that transitions into an S-curve
        path_X = 0:0.5:200; % 200 meters long path, sampled every 0.5m
        
        % Define a smooth S-curve using a combination of sine/cos or polynomial.
        % Let's use a smooth sine wave for the lateral profile:
        path_Y = zeros(size(path_X));
        for i = 1:length(path_X)
            if path_X(i) < 20
                path_Y(i) = 0; % Straight start
            elseif path_X(i) >= 20 && path_X(i) <= 80
                % Smooth transition lateral shift of 4 meters (lane change)
                path_Y(i) = 2 * (1 - cos(pi * (path_X(i) - 20) / 60)); 
            else
                path_Y(i) = 4; % Straight end
            end
        end
        
        % Compute reference heading (psi) using numerical gradients
        path_Psi = zeros(size(path_X));
        dx = gradient(path_X);
        dy = gradient(path_Y);
        for i = 1:length(path_X)
            path_Psi(i) = atan2(dy(i), dx(i));
        end
        
        % Combine into a single matrix for Simulink lookup
        % Rows: [X; Y; Psi] -> Dimension is exactly 3 x 401
        ref_map = [path_X; path_Y; path_Psi];
        
    else
        % FALLBACK BRANCH: Crucial for Simulink code generation.
        % Ensures ref_map has the exact same dimensions (3 x 401) and type 
        % even if ref_slct is not equal to 1.
        ref_map = zeros(3, 401); 
    end
end