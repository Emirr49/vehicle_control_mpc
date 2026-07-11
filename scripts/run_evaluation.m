%% run_evaluation.m
% Automated benchmarking framework for the four lateral controllers
% (MPC, Pure Pursuit, Stanley, PN) on vehicle_mpc.slx.
%
% Self-contained: does not modify parameters.m, path.m, any *_impl.m,
% or vehicle_mpc.slx. Defines Ctrl_Sel / acceleration itself since those
% are intentionally left commented out in parameters.m.

close all;

%% 1. Setup base workspace
run('parameters.m');   % defines Ts, T_mpc, Gains, MPC_Gains, init, lf, lr, L, max_steer
run('path.m');         % defines path_X, path_Y, path_Psi, reference_map

model = 'vehicle_mpc'; % parameters.m calls "clear" internally, so this must be set after it

if ~bdIsLoaded(model)
    load_system(model);
end

stopTime = str2double(get_param(model, 'StopTime'));

% From Workspace block requires structured time-series data, not a bare
% scalar. Hold acceleration at 0 across the full simulation horizon.
acceleration.time = [0; stopTime];
acceleration.signals.values = [0; 0];
acceleration.signals.dimensions = 1;

%% 2. Sequential execution loop
controllers = struct( ...
    'id',    {1, 2, 3, 4}, ...
    'field', {'mpc', 'pure_pursuit', 'stanley', 'pn'}, ...
    'label', {'MPC', 'Pure Pursuit', 'Stanley', 'PN'});

results = struct();

for k = 1:numel(controllers)
    for j = 1:4
        ref_slct = j
        Ctrl_Sel = controllers(k).id; %#ok<NASGU> % consumed by Multiport Switch via base workspace
    
        fprintf('Running simulation %d/%d: %s ...\n', k, numel(controllers), controllers(k).label);
    
        try
            tStart = tic;
            out = sim(model);
            execTime = toc(tStart);
            results.(controllers(k).field) = extractLog(out, execTime, controllers(k).label);
        catch ME
            warning('run_evaluation:simFailed', ...
                '%s: simulation failed to run - %s. Skipping this controller.', ...
                controllers(k).label, ME.message);
            results.(controllers(k).field) = extractLog([], NaN, controllers(k).label);
        end
    end
end

fprintf('All simulations complete.\n\n');

%% 3. Metrics computation table
fields = {controllers.field};
labels = {controllers.label};

MaxCrossTrackError = zeros(numel(fields), 1);
RMSCrossTrackError  = zeros(numel(fields), 1);
MaxHeadingError     = zeros(numel(fields), 1);
ControlSmoothness   = zeros(numel(fields), 1);
ExecTime_s          = zeros(numel(fields), 1);

for k = 1:numel(fields)
    r = results.(fields{k});

    if ~isempty(r.e_y)
        MaxCrossTrackError(k) = max(abs(r.e_y));
        RMSCrossTrackError(k) = rms(r.e_y);
    else
        MaxCrossTrackError(k) = NaN;
        RMSCrossTrackError(k) = NaN;
    end

    if ~isempty(r.e_psi)
        MaxHeadingError(k) = max(abs(r.e_psi));
    else
        MaxHeadingError(k) = NaN;
    end

    if numel(r.delta) > 1
        ControlSmoothness(k) = mean(abs(diff(r.delta) / Ts));
    else
        ControlSmoothness(k) = NaN;
    end

    ExecTime_s(k) = r.exec_time;
end

metricsTable = table(MaxCrossTrackError, RMSCrossTrackError, MaxHeadingError, ...
    ControlSmoothness, ExecTime_s, 'RowNames', labels);

disp('Controller Performance Metrics:');
disp(metricsTable);

%% 4. Visualization
colors = [ ...
    0.000, 0.447, 0.741;   % MPC          - blue
    0.850, 0.325, 0.098;   % Pure Pursuit - orange
    0.466, 0.674, 0.188;   % Stanley      - green
    0.494, 0.184, 0.556];  % PN           - purple

fig = figure('Name', 'Lateral Controller Benchmark', 'Color', 'w', ...
    'Position', [100, 100, 1000, 900]);

% Subplot 1: 2D trajectory
ax1 = subplot(3, 1, 1);
hold(ax1, 'on');
plot(ax1, path_X, path_Y, 'k--', 'LineWidth', 1.5, 'DisplayName', 'Reference Path');
for k = 1:numel(fields)
    r = results.(fields{k});
    plot(ax1, r.X, r.Y, 'Color', colors(k, :), 'LineWidth', 1.5, 'DisplayName', labels{k});
end
hold(ax1, 'off');
grid(ax1, 'on');
axis(ax1, 'equal');
xlabel(ax1, 'X Position (m)');
ylabel(ax1, 'Y Position (m)');
title(ax1, '2D Trajectory Tracking');
legend(ax1, 'Location', 'best');

% Subplot 2: Cross-track error history
ax2 = subplot(3, 1, 2);
hold(ax2, 'on');
for k = 1:numel(fields)
    r = results.(fields{k});
    plot(ax2, r.Time, r.e_y, 'Color', colors(k, :), 'LineWidth', 1.2, 'DisplayName', labels{k});
end
hold(ax2, 'off');
grid(ax2, 'on');
xlabel(ax2, 'Time (s)');
ylabel(ax2, 'Cross-Track Error e_y (m)');
title(ax2, 'Cross-Track Error History');
legend(ax2, 'Location', 'best');

% Subplot 3: Steering actuation
ax3 = subplot(3, 1, 3);
hold(ax3, 'on');
for k = 1:numel(fields)
    r = results.(fields{k});
    plot(ax3, r.Time, rad2deg(r.delta), 'Color', colors(k, :), 'LineWidth', 1.2, 'DisplayName', labels{k});
end
hold(ax3, 'off');
grid(ax3, 'on');
xlabel(ax3, 'Time (s)');
ylabel(ax3, 'Steering Angle \delta (deg)');
title(ax3, 'Steering Actuation');
legend(ax3, 'Location', 'best');

sgtitle(fig, 'Lateral Controller Benchmark: MPC vs Pure Pursuit vs Stanley vs PN');

%% 5. Save artifacts
save('evaluation_results.mat', 'results', 'metricsTable');
exportgraphics(fig, 'evaluation_comparison.png', 'Resolution', 150);
savefig(fig, 'evaluation_comparison.fig');

fprintf('Saved evaluation_results.mat, evaluation_comparison.png, evaluation_comparison.fig\n');

%% Local helper functions

function logEntry = extractLog(out, execTime, label)
    % Safely extract logged time-series signals from a SimulationOutput,
    % checking existence in logsout before indexing to avoid crashes.
    logEntry.label = label;
    logEntry.exec_time = execTime;

    if isempty(out) || ~isa(out, 'Simulink.SimulationOutput') || ~isprop(out, 'logsout') || isempty(out.logsout)
        warning('run_evaluation:noLogsout', ...
            '%s: out.logsout is missing or empty. Returning empty logs.', label);
        logEntry.Time = [];
        logEntry.X = [];
        logEntry.Y = [];
        logEntry.psi = [];
        logEntry.e_y = [];
        logEntry.e_psi = [];
        logEntry.delta = [];
        return;
    end

    logsout = out.logsout;

    [logEntry.Time, logEntry.X]     = getSig(logsout, 'x', label);
    [~,              logEntry.Y]     = getSig(logsout, 'y', label);
    [~,              logEntry.psi]   = getSig(logsout, 'psi', label);
    [~,              logEntry.e_y]   = getSig(logsout, 'e_y', label);
    [~,              logEntry.e_psi] = getSig(logsout, 'e_psi', label);
    [~,              logEntry.delta] = getSig(logsout, 'steering_angle', label);
end

function [t, data] = getSig(logsout, name, label)
    % Return time/data for a named signal in a logsout Dataset, or empty
    % arrays with a warning if the signal is not present.
    t = [];
    data = [];

    if ~ismember(name, logsout.getElementNames)
        warning('run_evaluation:missingSignal', ...
            '%s: signal "%s" not found in logsout. Skipping.', label, name);
        return;
    end

    sig = logsout.get(name);
    t = sig.Values.Time;
    data = sig.Values.Data;
end
