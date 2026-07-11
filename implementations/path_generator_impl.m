%% Phase 2: Reference Trajectory Parameters
function ref_map = path_generator_impl(ref_slct)
    N = 401;
    path_X = 0:0.5:200; % 200 meters long path, sampled every 0.5m (fixed 401 samples for codegen)
    path_Y = zeros(1, N);

    if ref_slct == 1
        % S-curve: a genuine double-bend maneuver. The lateral offset
        % traces one full sine period (curves to +A, then to -A) between
        % two straight sections, so the path bends one way then the other
        % and returns to the centerline - the actual shape of an "S",
        % unlike a single one-directional lane shift.
        A = 2.0;    % Peak lateral deviation (m)
        x0 = 60;    % Start of the S-curve region (m)
        x1 = 140;   % End of the S-curve region (m)
        for i = 1:N
            if path_X(i) < x0
                path_Y(i) = 0; % Straight start
            elseif path_X(i) <= x1
                path_Y(i) = A * sin(2 * pi * (path_X(i) - x0) / (x1 - x0));
            else
                path_Y(i) = 0; % Straight end
            end
        end

    elseif ref_slct == 2
        % Straight line: zero-curvature baseline/sanity path.
        path_Y = zeros(1, N);

    elseif ref_slct == 3
        % Single lane change: one smooth lateral shift (raised-cosine
        % transition) between two straight sections, e.g. an overtake.
        shift = 4;  % Lane shift distance (m)
        x0 = 20;    % Start of the transition (m)
        x1 = 80;    % End of the transition (m)
        for i = 1:N
            if path_X(i) < x0
                path_Y(i) = 0; % Straight start
            elseif path_X(i) <= x1
                path_Y(i) = (shift / 2) * (1 - cos(pi * (path_X(i) - x0) / (x1 - x0)));
            else
                path_Y(i) = shift; % Straight end
            end
        end

    elseif ref_slct == 4
        % Constant-radius circular arc: sustained-curvature cornering
        % test, useful for exposing steady-state tracking error in
        % geometric controllers (Pure Pursuit / Stanley).
        R = 200; % Turn radius (m)
        theta = path_X / R;
        path_X = R * sin(theta);
        path_Y = R * (1 - cos(theta));

    else
        % FALLBACK BRANCH: Crucial for Simulink code generation.
        % Ensures ref_map has the exact same dimensions (3 x 401) and type
        % even if ref_slct does not match a defined path.
        path_X = zeros(1, N);
        path_Y = zeros(1, N);
    end

    % Compute reference heading (psi) using numerical gradients
    path_Psi = zeros(1, N);
    dx = gradient(path_X);
    dy = gradient(path_Y);
    for i = 1:N
        path_Psi(i) = atan2(dy(i), dx(i));
    end

    % Combine into a single matrix for Simulink lookup
    % Rows: [X; Y; Psi] -> Dimension is exactly 3 x 401
    ref_map = [path_X; path_Y; path_Psi];
end
