%% ========================================================================
%  DC MOTOR STATE-DEPENDENT FRICTION DISCOVERY CANVAS (STICTION VS COULOMB)
%  ========================================================================

cfg = core.build_cfg();
Ts = 1 / cfg.mcu.sampleRateHz;
u_min = cfg.actuator.lowerLimit;
u_max = cfg.actuator.upperLimit;
protocol = core.build_firmware_protocol_contract(cfg.actuator);

% Calculate Experiment Duration Based on System Dynamics ---
% To isolate a static non-linearity, the ramp must be slow.
% The input must spend at least 60 complete settling cycles during the sweep.
settling_time = (4 * tau) + input_delay; 
ramp_duration = max(12, 60 * settling_time);

t_phase = 0:Ts:ramp_duration-Ts;
N_phase = length(t_phase);

% TODO: Support negative actuator inputs when cfg.actuator.lowerLimit is below zero.
% [CHANGED] Synthesize a zero-anchored triangle wave: 0 -> max -> min -> 0
u_start = u_min;
ramp_up_init  = linspace(u_start, u_max, round(N_phase/2));
ramp_down     = linspace(u_max, u_min, N_phase);
ramp_up_final = linspace(u_min, u_start, round(N_phase/2));

u_raw = [ramp_up_init, ramp_down, ramp_up_final]; % [CHANGED] Full continuous triangle
u_deadzone_test = round(u_raw); % Force discrete 8-bit microcontroller PWM integers
minimum_experiment_count = 5;


%% ========================================================================
%  PHASE 2: HARDWARE DATA CAPTURE LAYER
%  ========================================================================
appliedCommand = core.cast_actuator_command_values(cfg.actuator, u_deadzone_test);
rawRuns = cell(minimum_experiment_count, 1);
fprintf("Running deadzone ramp experiments: %.0f\n", minimum_experiment_count);

for experiment_index = 1:minimum_experiment_count
    runName = sprintf( ...
        "deadzone ramp experiment %02d of %02d", ...
        experiment_index, ...
        minimum_experiment_count);
    fprintf("  deadzone ramp progress: %5.1f%% (%02d/%02d)\n", ...
        100 * experiment_index / minimum_experiment_count, ...
        experiment_index, ...
        minimum_experiment_count);

    rawRuns{experiment_index} = core.acquire_validated_run(cfg, protocol, appliedCommand, runName);

    apply_cooldown_between_runs( ...
        settling_time, ...
        experiment_index, ...
        minimum_experiment_count);
end


%% ========================================================================
%  PHASE 3: DYNAMIC TIMELINE COMPENSATION & RE-ALIGNMENT
%  ========================================================================
% Shift the output vectors backward to align raw readings with causal events,
% factoring in transport lag and core inertial charge phases.
lag_seconds = input_delay + tau;
samples_to_shift = round(lag_seconds / Ts);

u_run_data = cell(minimum_experiment_count, 1);
y_run_data = cell(minimum_experiment_count, 1);
u_compensated_runs = cell(minimum_experiment_count, 1);
y_compensated_runs = cell(minimum_experiment_count, 1);
noise_sample_count = min(max(1, round(1 / Ts)), numel(appliedCommand));
noise_floor_samples = zeros(1, noise_sample_count * minimum_experiment_count);

for experiment_index = 1:minimum_experiment_count
    rawRun = rawRuns{experiment_index};
    u_run_data{experiment_index} = double(rawRun.u(:)).';
    y_run_data{experiment_index} = double(rawRun.y(:)).';

    if samples_to_shift >= numel(u_run_data{experiment_index})
        error("Deadzone:LagExceedsRunLength", ...
            "Lag compensation requires %.0f samples, but deadzone run %.0f only has %.0f samples.", ...
            samples_to_shift, ...
            experiment_index, ...
            numel(u_run_data{experiment_index}));
    end

    u_compensated_runs{experiment_index} = ...
        u_run_data{experiment_index}(1 : end - samples_to_shift);
    y_compensated_runs{experiment_index} = ...
        y_run_data{experiment_index}(samples_to_shift + 1 : end);

    noise_sample_indices = ...
        ((experiment_index - 1) * noise_sample_count + 1):(experiment_index * noise_sample_count);
    noise_floor_samples(noise_sample_indices) = ...
        y_run_data{experiment_index}(1:noise_sample_count);
end

u_deadzone_test = [u_run_data{:}];
y_measured = [y_run_data{:}];
u_compensated = [u_compensated_runs{:}];
y_compensated = [y_compensated_runs{:}];
N_comp = length(u_compensated);


%% ========================================================================
%  PHASE 4: STATE-DEPENDENT EXTRACTION ROUTINE (NO FILTERING)
%  ========================================================================
% Establish a rigorous sensor resting noise floor limit (3x standard deviation)
noise_floor_rad_s = 3 * std(noise_floor_samples);
if noise_floor_rad_s < 0.2, noise_floor_rad_s = 0.5; end

% Dynamic classification workspace allocations
u_pos_breakaway = zeros(1, N_comp);   y_pos_breakaway = zeros(1, N_comp);
u_pos_stall     = zeros(1, N_comp);   y_pos_stall     = zeros(1, N_comp);
u_neg_breakaway = zeros(1, N_comp);   y_neg_breakaway = zeros(1, N_comp);
u_neg_stall     = zeros(1, N_comp);   y_neg_stall     = zeros(1, N_comp);
pos_breakaway_count = 0;
pos_stall_count = 0;
neg_breakaway_count = 0;
neg_stall_count = 0;
pos_stiction_by_run = NaN(minimum_experiment_count, 1);
pos_coulomb_by_run = NaN(minimum_experiment_count, 1);
neg_stiction_by_run = NaN(minimum_experiment_count, 1);
neg_coulomb_by_run = NaN(minimum_experiment_count, 1);

% Parse the data timeline tracking velocity history state transitions
for experiment_index = 1:minimum_experiment_count
    run_u_compensated = u_compensated_runs{experiment_index};
    run_y_compensated = y_compensated_runs{experiment_index};
    run_pos_breakaway = zeros(1, numel(run_u_compensated));
    run_pos_stall = zeros(1, numel(run_u_compensated));
    run_neg_breakaway = zeros(1, numel(run_u_compensated));
    run_neg_stall = zeros(1, numel(run_u_compensated));
    run_pos_breakaway_count = 0;
    run_pos_stall_count = 0;
    run_neg_breakaway_count = 0;
    run_neg_stall_count = 0;

    for i = 2:numel(run_u_compensated)
        u_curr = run_u_compensated(i);
        y_prev = run_y_compensated(i-1);
        y_curr = run_y_compensated(i);

        if u_curr >= 0
            % A. POSITIVE BREAKAWAY: Standing still -> spinning forward
            if abs(y_prev) <= noise_floor_rad_s && y_curr > noise_floor_rad_s
                pos_breakaway_count = pos_breakaway_count + 1;
                u_pos_breakaway(pos_breakaway_count) = u_curr;
                y_pos_breakaway(pos_breakaway_count) = y_curr;
                run_pos_breakaway_count = run_pos_breakaway_count + 1;
                run_pos_breakaway(run_pos_breakaway_count) = u_curr;
            end
            % B. POSITIVE STALL: Spinning forward -> ground to a halt
            if y_prev > noise_floor_rad_s && abs(y_curr) <= noise_floor_rad_s
                pos_stall_count = pos_stall_count + 1;
                u_pos_stall(pos_stall_count) = u_curr;
                y_pos_stall(pos_stall_count) = y_prev;
                run_pos_stall_count = run_pos_stall_count + 1;
                run_pos_stall(run_pos_stall_count) = u_curr;
            end
        else
            % C. NEGATIVE BREAKAWAY: Standing still -> spinning backward
            if abs(y_prev) <= noise_floor_rad_s && y_curr < -noise_floor_rad_s
                neg_breakaway_count = neg_breakaway_count + 1;
                u_neg_breakaway(neg_breakaway_count) = u_curr;
                y_neg_breakaway(neg_breakaway_count) = y_curr;
                run_neg_breakaway_count = run_neg_breakaway_count + 1;
                run_neg_breakaway(run_neg_breakaway_count) = u_curr;
            end
            % D. NEGATIVE STALL: Spinning backward -> ground to a halt
            if y_prev < -noise_floor_rad_s && abs(y_curr) <= noise_floor_rad_s
                neg_stall_count = neg_stall_count + 1;
                u_neg_stall(neg_stall_count) = u_curr;
                y_neg_stall(neg_stall_count) = y_prev;
                run_neg_stall_count = run_neg_stall_count + 1;
                run_neg_stall(run_neg_stall_count) = u_curr;
            end
        end
    end

    if run_pos_breakaway_count > 0
        pos_stiction_by_run(experiment_index) = min(run_pos_breakaway(1:run_pos_breakaway_count));
    end
    if run_pos_stall_count > 0
        pos_coulomb_by_run(experiment_index) = max(run_pos_stall(1:run_pos_stall_count));
    end
    if run_neg_breakaway_count > 0
        neg_stiction_by_run(experiment_index) = max(run_neg_breakaway(1:run_neg_breakaway_count));
    end
    if run_neg_stall_count > 0
        neg_coulomb_by_run(experiment_index) = min(run_neg_stall(1:run_neg_stall_count));
    end
end

u_pos_breakaway = u_pos_breakaway(1:pos_breakaway_count);
y_pos_breakaway = y_pos_breakaway(1:pos_breakaway_count);
u_pos_stall = u_pos_stall(1:pos_stall_count);
y_pos_stall = y_pos_stall(1:pos_stall_count);
u_neg_breakaway = u_neg_breakaway(1:neg_breakaway_count);
y_neg_breakaway = y_neg_breakaway(1:neg_breakaway_count);
u_neg_stall = u_neg_stall(1:neg_stall_count);
y_neg_stall = y_neg_stall(1:neg_stall_count);

% Extract final structural thresholds programmatically
stiction_percentile = 75;
coulomb_percentile = 50;
minimum_meaningful_velocity_percentile = 75;
pos_stiction = NaN; pos_coulomb = NaN;
pos_stiction_candidates = pos_stiction_by_run(isfinite(pos_stiction_by_run));
pos_coulomb_candidates = pos_coulomb_by_run(isfinite(pos_coulomb_by_run));
if ~isempty(pos_stiction_candidates)
    pos_stiction = local_percentile( ...
        pos_stiction_candidates, ...
        stiction_percentile);
end
if ~isempty(pos_coulomb_candidates)
    pos_coulomb = local_percentile( ...
        pos_coulomb_candidates, ...
        coulomb_percentile);
end

neg_stiction = NaN; neg_coulomb = NaN;
neg_stiction_candidates = neg_stiction_by_run(isfinite(neg_stiction_by_run));
neg_coulomb_candidates = neg_coulomb_by_run(isfinite(neg_coulomb_by_run));
if ~isempty(neg_stiction_candidates)
    neg_stiction = -local_percentile( ...
        abs(neg_stiction_candidates), ...
        stiction_percentile);
end
if ~isempty(neg_coulomb_candidates)
    neg_coulomb = -local_percentile( ...
        abs(neg_coulomb_candidates), ...
        coulomb_percentile);
end

positive_minimum_meaningful_velocity = NaN;
positive_velocity_candidates = [y_pos_breakaway y_pos_stall];
positive_velocity_candidates = ...
    positive_velocity_candidates(positive_velocity_candidates > noise_floor_rad_s);
if ~isempty(positive_velocity_candidates)
    positive_minimum_meaningful_velocity = ...
        local_percentile( ...
            positive_velocity_candidates, ...
            minimum_meaningful_velocity_percentile);
end

negative_minimum_meaningful_velocity = NaN;
negative_velocity_candidates = abs([y_neg_breakaway y_neg_stall]);
negative_velocity_candidates = ...
    negative_velocity_candidates(negative_velocity_candidates > noise_floor_rad_s);
if ~isempty(negative_velocity_candidates)
    negative_minimum_meaningful_velocity = ...
        local_percentile( ...
            negative_velocity_candidates, ...
            minimum_meaningful_velocity_percentile);
end


%% ========================================================================
%  PHASE 5: OUTPUT EXTRACTION REPORT VERDICT
%  ========================================================================
fprintf('\n===================================================\n');
fprintf('    DISCOVERED FRICTION HYSTERESIS PROFILE          \n');
fprintf('===================================================\n');
fprintf('Threshold aggregation: stiction P%.0f, Coulomb P%.0f across per-run estimates\n', ...
    stiction_percentile, ...
    coulomb_percentile);
if ~isnan(pos_stiction) && ~isnan(pos_coulomb)
    fprintf('Positive Direction (Forward Velocity):\n');
    fprintf('  Static Stiction (Breakaway from 0) : PWM = %.2f\n', pos_stiction);
    fprintf('  Dynamic Coulomb (Stall coming down): PWM = %.2f\n', pos_coulomb);
    fprintf('  Stiction-to-Coulomb Delta          : %.2f PWM counts\n', pos_stiction - pos_coulomb);
    fprintf('  Minimum Meaningful Velocity        : %.2f rad/s\n', positive_minimum_meaningful_velocity);
end

% [CHANGED] Protect negative print block if u_min is 0 and no negative data exists
if ~isnan(neg_stiction) && ~isnan(neg_coulomb)
    fprintf('\nNegative Direction (Reverse Velocity):\n');
    fprintf('  Static Stiction (Breakaway from 0) : PWM = %.2f\n', neg_stiction);
    fprintf('  Dynamic Coulomb (Stall coming down): PWM = %.2f\n', neg_coulomb);
    fprintf('  Stiction-to-Coulomb Delta          : %.2f PWM counts\n', abs(neg_stiction - neg_coulomb));
    fprintf('  Minimum Meaningful Velocity        : %.2f rad/s\n', negative_minimum_meaningful_velocity);
end
fprintf('===================================================\n\n');

motor_parameters_path = build_motor_parameters_path(cfg.closedLoopMCUProject);
write_motor_parameters_file( ...
    motor_parameters_path, ...
    pos_stiction, ...
    pos_coulomb, ...
    positive_minimum_meaningful_velocity, ...
    noise_floor_rad_s);


%% ========================================================================
%  PHASE 6: VISUAL VALIDATION PLOT MAPS
%  ========================================================================
% [CHANGED] Expanded figure to include time-domain context and rich annotations
figure('Name', 'Multi-Tier Friction Analysis Engine', 'NumberTitle', 'off', 'Position', [100, 100, 900, 700]);
t_comp = 0:Ts:(Ts*(N_comp-1));

% --- Subplot 1: Time Domain Overview ---
subplot(2,1,1);
yyaxis left;
plot(t_comp, u_compensated, 'b-', 'LineWidth', 1.5);
ylabel('Input Command (PWM)');
ylim([u_min - 10, u_max + 10]);

yyaxis right;
plot(t_comp, y_compensated, 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2);
ylabel('Measured Velocity (rad/s)');
yline(noise_floor_rad_s, '--k', 'Noise Floor', 'Alpha', 0.4);
if u_min < 0, yline(-noise_floor_rad_s, '--k', 'Alpha', 0.4); end

title('Temporal Alignment: Input Triangle vs. Output Velocity');
xlabel('Time (s)');
grid on;

% --- Subplot 2: Hysteresis Phase Map ---
subplot(2,1,2);
plot(u_compensated, y_compensated, '.', ...
    'Color', [0.75 0.75 0.75], ...
    'MarkerSize', 5, ...
    'DisplayName', 'Aligned ramp samples');
hold on;
grid on;

% [CHANGED] Highlight deadzone width using a shaded patch for visual clarity
if ~isnan(pos_stiction) && ~isnan(pos_coulomb)
    fill([pos_coulomb pos_stiction pos_stiction pos_coulomb], ...
         [min(y_compensated) min(y_compensated) max(y_compensated) max(y_compensated)], ...
         'r', 'FaceAlpha', 0.05, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end

% Overlay color-coded transition points discovered by the history tracker
if ~isempty(u_pos_breakaway)
    plot(u_pos_breakaway, y_pos_breakaway, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 7, 'DisplayName', 'Pos Stiction (Breakaway)');
    xline(pos_stiction, '--r', sprintf('Stiction P%.0f: %.2f', stiction_percentile, pos_stiction), ...
        'LineWidth', 1.2, ...
        'LabelVerticalAlignment', 'top', ...
        'HandleVisibility', 'off');
end
if ~isempty(u_pos_stall)
    plot(u_pos_stall,     y_pos_stall,     'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 7, 'DisplayName', 'Pos Coulomb (Stall)');
    xline(pos_coulomb,  ':b',  sprintf('Coulomb P%.0f: %.2f', coulomb_percentile, pos_coulomb), ...
        'LineWidth', 1.5, ...
        'LabelVerticalAlignment', 'bottom', ...
        'HandleVisibility', 'off');
end
if ~isempty(u_neg_breakaway)
    plot(u_neg_breakaway, y_neg_breakaway, 'mo', 'MarkerFaceColor', 'm', 'MarkerSize', 7, 'DisplayName', 'Neg Stiction (Breakaway)');
    xline(neg_stiction, '--m', sprintf('Stiction P%.0f: %.2f', stiction_percentile, neg_stiction), ...
        'LineWidth', 1.2, ...
        'LabelVerticalAlignment', 'top', ...
        'HandleVisibility', 'off');
end
if ~isempty(u_neg_stall)
    plot(u_neg_stall,     y_neg_stall,     'co', 'MarkerFaceColor', 'c', 'MarkerSize', 7, 'DisplayName', 'Neg Coulomb (Stall)');
    xline(neg_coulomb,  ':c',  sprintf('Coulomb P%.0f: %.2f', coulomb_percentile, neg_coulomb), ...
        'LineWidth', 1.5, ...
        'LabelVerticalAlignment', 'bottom', ...
        'HandleVisibility', 'off');
end

yline([-noise_floor_rad_s, noise_floor_rad_s], ':k', ...
    'LineWidth', 1.1, ...
    'HandleVisibility', 'off');

title('DC Motor Friction Profile Map: Stiction vs Coulomb');
xlabel('Actuator Input Command (PWM Code)');
ylabel('Lag-Compensated Velocity (rad/s)');
legend('Location', 'northwest');

function apply_cooldown_between_runs(cooldownSeconds, runIndex, runCount)
if runIndex >= runCount || cooldownSeconds <= 0
    return
end

pause(cooldownSeconds);
end

function value = local_percentile(values, percentile)
values = sort(double(values(:)), "ascend");

if isempty(values)
    value = nan;
    return
end

if isscalar(values)
    value = values(1);
    return
end

position = 1 + (numel(values) - 1) * percentile / 100;
lowerIndex = floor(position);
upperIndex = ceil(position);

if lowerIndex == upperIndex
    value = values(lowerIndex);
    return
end

fraction = position - lowerIndex;
value = values(lowerIndex) + fraction * (values(upperIndex) - values(lowerIndex));
end

function motorParametersPath = build_motor_parameters_path(closedLoopProject)
closedLoopProjectPath = strtrim(string(closedLoopProject.path));
if strlength(closedLoopProjectPath) == 0
    error("Deadzone:MissingClosedLoopProjectPath", ...
        "closedLoopMCUProject.path is required to write motor_parameters.txt.");
end

openLoopRoot = fileparts(fileparts(mfilename("fullpath")));
closedLoopProjectPath = fullfile(openLoopRoot, closedLoopProjectPath);
motorParametersPath = fullfile(closedLoopProjectPath, "..", "motor_parameters.txt");
end

function write_motor_parameters_file( ...
    motorParametersPath, ...
    forwardBreakawayPwm, ...
    forwardCoulombPwm, ...
    minimumMeaningfulForwardVelocityRadPerSec, ...
    stoppedVelocityThresholdRadPerSec)
validate_motor_parameter( ...
    forwardBreakawayPwm, ...
    "Deadzone:InvalidForwardBreakawayPwm", ...
    "Forward breakaway PWM");
validate_motor_parameter( ...
    forwardCoulombPwm, ...
    "Deadzone:InvalidForwardCoulombPwm", ...
    "Forward Coulomb PWM");
validate_motor_parameter( ...
    minimumMeaningfulForwardVelocityRadPerSec, ...
    "Deadzone:InvalidMinimumMeaningfulForwardVelocity", ...
    "Minimum meaningful forward velocity");
validate_motor_parameter( ...
    stoppedVelocityThresholdRadPerSec, ...
    "Deadzone:InvalidStoppedVelocityThreshold", ...
    "Stopped velocity threshold");
if forwardBreakawayPwm < forwardCoulombPwm
    error("Deadzone:InconsistentForwardFrictionParameters", ...
        "Forward breakaway PWM %.9g must be greater than or equal to forward Coulomb PWM %.9g.", ...
        forwardBreakawayPwm, ...
        forwardCoulombPwm);
end
if minimumMeaningfulForwardVelocityRadPerSec <= stoppedVelocityThresholdRadPerSec
    error("Deadzone:InconsistentForwardVelocityParameters", ...
        "Minimum meaningful forward velocity %.9g must be greater than stopped velocity threshold %.9g.", ...
        minimumMeaningfulForwardVelocityRadPerSec, ...
        stoppedVelocityThresholdRadPerSec);
end

targetFolder = fileparts(motorParametersPath);
if exist(targetFolder, "dir") ~= 7
    error("Deadzone:MissingMotorParametersFolder", ...
        "Motor parameters folder does not exist: %s", ...
        targetFolder);
end

fileId = fopen(motorParametersPath, "w");
if fileId < 0
    error("Deadzone:MotorParametersFileOpenFailed", ...
        "Could not open motor parameters file for writing: %s", ...
        motorParametersPath);
end

fileCleanup = onCleanup(@() fclose(fileId));
fprintf(fileId, "# Generated by open_loop/sys_id/a6_deadzone.m\n");
fprintf(fileId, "# Re-run that script after changing motor hardware, supply voltage, or drivetrain friction.\n\n");
fprintf(fileId, "FORWARD_BREAKAWAY_PWM=%.9g\n", forwardBreakawayPwm);
fprintf(fileId, "FORWARD_COULOMB_PWM=%.9g\n", forwardCoulombPwm);
fprintf(fileId, ...
    "MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC=%.9g\n", ...
    minimumMeaningfulForwardVelocityRadPerSec);
fprintf(fileId, ...
    "STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC=%.9g\n", ...
    stoppedVelocityThresholdRadPerSec);
clear fileCleanup

fprintf("Wrote motor parameters: %s\n", motorParametersPath);
end

function validate_motor_parameter(value, errorId, label)
if isscalar(value) && isfinite(value) && value > 0
    return
end

error(errorId, "%s must be a positive finite scalar before writing motor_parameters.txt.", label);
end
