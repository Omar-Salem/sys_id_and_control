%% ========================================================================
%  DEADZONE STAIRCASE DISCOVERY
%  ========================================================================
addpath(fileparts(fileparts(mfilename("fullpath"))));

cfg = core.build_cfg();
protocol = core.build_firmware_protocol_contract(cfg.actuator);

sample_rate_hz = double(cfg.mcu.sampleRateHz);
command_step_fraction = 0.01;
repeat_count = 5;
confirmation_count = 3;

settle_sample_count = ceil(double(input_delay + 4 * tau) * sample_rate_hz);
measure_sample_count = ceil(double(4 * tau) * sample_rate_hz);
samples_per_level = settle_sample_count + measure_sample_count;

if settle_sample_count < 1 || measure_sample_count < 2
    error("Deadzone:InvalidDynamicsWindow", ...
        "Fitted dynamics give %.0f settle samples and %.0f measurement samples.", ...
        settle_sample_count, ...
        measure_sample_count);
end

command_levels = build_command_levels(cfg.actuator, command_step_fraction);
command_increment = min(abs(diff(double(command_levels))));
one_step_output = abs(double(gain)) * command_increment;
response_direction = sign(double(gain));

if response_direction == 0 || ~isfinite(response_direction)
    error("Deadzone:InvalidPlantGain", ...
        "Fitted plant gain must be finite and nonzero.");
end

search_chunk_count = max( ...
    confirmation_count, ...
    2 * confirmation_count);
noise_sigma_multiplier = comparison_sigma_multiplier( ...
    repeat_count * numel(command_levels) * 2);

fprintf('\n===================================================\n');
fprintf('    DEADZONE STAIRCASE DISCOVERY                    \n');
fprintf('===================================================\n');
fprintf('Command range              : %.0f -> %.0f %s\n', ...
    double(cfg.actuator.lowerLimit), ...
    double(cfg.actuator.upperLimit), ...
    cfg.actuator.units);
fprintf('Command step               : %.2f%% of range\n', ...
    100 * command_step_fraction);
fprintf('Repeats                    : %.0f\n', repeat_count);
fprintf('Confirming levels          : %.0f\n', confirmation_count);
fprintf('Search chunk               : %.0f levels\n', search_chunk_count);
fprintf('Settle then measure        : %.0f + %.0f samples\n', ...
    settle_sample_count, ...
    measure_sample_count);
fprintf('One-step fitted response   : %.6g %s\n', ...
    one_step_output, ...
    cfg.output.units);
fprintf('Noise threshold reference  : %.3g sigma\n', ...
    noise_sigma_multiplier);
fprintf('===================================================\n');

results = repmat(make_empty_result(), repeat_count, 1);

for run_index = 1:repeat_count
    fprintf('\nSweep %.0f/%.0f\n', run_index, repeat_count);
    [~, results(run_index)] = run_deadzone_sweep( ...
        cfg, ...
        protocol, ...
        command_levels, ...
        samples_per_level, ...
        measure_sample_count, ...
        response_direction, ...
        one_step_output, ...
        noise_sigma_multiplier, ...
        confirmation_count, ...
        search_chunk_count, ...
        run_index);
    fprintf('  peak %.6g, breakaway %.6g, hold %.6g, dropout %.6g, threshold %.6g\n', ...
        results(run_index).PeakPwm, ...
        results(run_index).UpBreakawayPwm, ...
        results(run_index).DownHoldPwm, ...
        results(run_index).DownDropoutPwm, ...
        results(run_index).MovementThreshold);
end

result_table = struct2table(results);

fprintf('\n===================================================\n');
fprintf('    DEADZONE SWEEP RESULTS                          \n');
fprintf('===================================================\n');
disp(result_table);

forward_breakaway_pwm = median_finite(result_table.UpBreakawayPwm);
forward_coulomb_pwm = median_finite(result_table.DownHoldPwm);
forward_dropout_pwm = median_finite(result_table.DownDropoutPwm);
deadzone_hysteresis_pwm = median_finite(result_table.HysteresisPwm);
minimum_meaningful_forward_velocity_rad_per_sec = ...
    median_finite(result_table.MovementThreshold);
stopped_velocity_threshold_rad_per_sec = ...
    median_finite(result_table.StoppedVelocityThreshold);
positive_scalar = @(value) isscalar(value) && isfinite(value) && value > 0;

breakaway_count = sum(isfinite(result_table.UpBreakawayPwm));
hold_count = sum(isfinite(result_table.DownHoldPwm));
ready_to_write = breakaway_count == repeat_count && ...
    hold_count == repeat_count && ...
    positive_scalar(forward_breakaway_pwm) && ...
    positive_scalar(forward_coulomb_pwm) && ...
    positive_scalar(minimum_meaningful_forward_velocity_rad_per_sec) && ...
    positive_scalar(stopped_velocity_threshold_rad_per_sec) && ...
    forward_breakaway_pwm >= forward_coulomb_pwm;

fprintf('\n===================================================\n');
fprintf('    DEADZONE SUMMARY                                \n');
fprintf('===================================================\n');
fprintf('Forward breakaway PWM     : %.6g %s\n', ...
    forward_breakaway_pwm, ...
    cfg.actuator.units);
fprintf('Forward running hold PWM  : %.6g %s\n', ...
    forward_coulomb_pwm, ...
    cfg.actuator.units);
fprintf('Forward dropout PWM       : %.6g %s\n', ...
    forward_dropout_pwm, ...
    cfg.actuator.units);
fprintf('Deadzone hysteresis       : %.6g %s\n', ...
    deadzone_hysteresis_pwm, ...
    cfg.actuator.units);
fprintf('Breakaway detections      : %.0f/%.0f\n', ...
    breakaway_count, ...
    repeat_count);
fprintf('Hold detections           : %.0f/%.0f\n', ...
    hold_count, ...
    repeat_count);
fprintf('===================================================\n');

if ready_to_write
    motor_parameters_path = fullfile( ...
        fileparts(fileparts(mfilename("fullpath"))), ...
        string(cfg.closedLoopMCUProject.path), ...
        "..", ...
        "motor_parameters.txt");
    file_id = fopen(motor_parameters_path, "w");
    if file_id < 0
        error("Deadzone:MotorParametersFileOpenFailed", ...
            "Could not open motor parameters file: %s", ...
            motor_parameters_path);
    end

    cleanup = onCleanup(@() fclose(file_id));
    fprintf(file_id, "# Generated by open_loop/sys_id/a1_deadzone.m\n\n");
    fprintf(file_id, "FORWARD_BREAKAWAY_PWM=%.9g\n", forward_breakaway_pwm);
    fprintf(file_id, "FORWARD_COULOMB_PWM=%.9g\n", forward_coulomb_pwm);
    fprintf(file_id, ...
        "MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC=%.9g\n", ...
        minimum_meaningful_forward_velocity_rad_per_sec);
    fprintf(file_id, ...
        "STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC=%.9g\n", ...
        stopped_velocity_threshold_rad_per_sec);
    clear cleanup
    fprintf("Wrote motor parameters: %s\n", motor_parameters_path);
else
    fprintf('motor_parameters.txt was not written because the threshold set is incomplete.\n');
end

function [summary, result] = run_deadzone_sweep( ...
    cfg, protocol, command_levels, samples_per_level, measure_sample_count, ...
    response_direction, one_step_output, noise_sigma_multiplier, ...
    confirmation_count, search_chunk_count, run_index)
level_count = numel(command_levels);
peak_index = min(level_count, 1 + search_chunk_count);

while true
    search_summary = acquire_sequence( ...
        cfg, ...
        protocol, ...
        command_levels(1:peak_index), ...
        samples_per_level, ...
        measure_sample_count, ...
        sprintf("deadzone search %.0f peak %.0f", ...
            run_index, ...
            double(command_levels(peak_index))));
    threshold = movement_threshold( ...
        search_summary.Samples{1}, ...
        one_step_output, ...
        noise_sigma_multiplier);
    moving = is_moving( ...
        search_summary.Output, ...
        threshold.Baseline, ...
        threshold.Movement, ...
        response_direction);
    breakaway_index = first_confirmed(moving, true, confirmation_count);

    if isfinite(breakaway_index) || peak_index == level_count
        break
    end

    peak_index = min(level_count, peak_index + search_chunk_count);
end

if ~isfinite(breakaway_index)
    summary = search_summary;
    summary.UpCount = peak_index;
    summary.DownCount = 0;
    result = make_result(run_index, command_levels(peak_index), threshold);
    return
end

peak_index = min(level_count, breakaway_index + confirmation_count);

while true
    levels = command_levels(1:peak_index);
    summary = acquire_sequence( ...
        cfg, ...
        protocol, ...
        [levels(:); flipud(levels(:))], ...
        samples_per_level, ...
        measure_sample_count, ...
        sprintf("deadzone final %.0f peak %.0f", ...
            run_index, ...
            double(command_levels(peak_index))));
    summary.UpCount = peak_index;
    summary.DownCount = peak_index;
    threshold = movement_threshold( ...
        summary.Samples{1}, ...
        one_step_output, ...
        noise_sigma_multiplier);
    result = analyze_final_sweep( ...
        summary, ...
        run_index, ...
        threshold, ...
        response_direction, ...
        confirmation_count);

    if isfinite(result.UpBreakawayPwm) && isfinite(result.DownHoldPwm)
        return
    end

    if peak_index == level_count
        return
    end

    peak_index = min(level_count, peak_index + confirmation_count);
end
end

function summary = acquire_sequence( ...
    cfg, protocol, command_sequence, samples_per_level, measure_sample_count, ...
    run_name)
command_sequence = command_sequence(:);
applied_command = repelem(command_sequence, samples_per_level);
applied_command = core.cast_actuator_command_values(cfg.actuator, applied_command);
raw_run = core.acquire_raw_run(cfg, protocol, applied_command, run_name);
core.validate_finite_vector(raw_run.y, "y", run_name);

level_count = numel(command_sequence);
output = zeros(level_count, 1);
samples = cell(level_count, 1);
y = double(raw_run.y(:));

for level_index = 1:level_count
    level_end = level_index * samples_per_level;
    measure_start = level_end - measure_sample_count + 1;
    level_samples = y(measure_start:level_end);
    samples{level_index} = level_samples(:);
    output(level_index) = median(level_samples);
end

summary = struct();
summary.Command = double(command_sequence);
summary.Output = output;
summary.Samples = samples;
summary.RawRun = raw_run;
summary.UpCount = level_count;
summary.DownCount = 0;
end

function result = analyze_final_sweep( ...
    summary, run_index, threshold, response_direction, confirmation_count)
up_index = 1:summary.UpCount;
down_index = (summary.UpCount + 1):(summary.UpCount + summary.DownCount);
up_command = summary.Command(up_index);
down_command = summary.Command(down_index);
up_output = summary.Output(up_index);
down_output = summary.Output(down_index);

up_moving = is_moving( ...
    up_output, ...
    threshold.Baseline, ...
    threshold.Movement, ...
    response_direction);
down_moving = is_moving( ...
    down_output, ...
    threshold.Baseline, ...
    threshold.Movement, ...
    response_direction);

breakaway_index = first_confirmed(up_moving, true, confirmation_count);
first_down_moving = first_confirmed(down_moving, true, confirmation_count);

breakaway_pwm = NaN;
hold_pwm = NaN;
dropout_pwm = NaN;

if isfinite(breakaway_index)
    breakaway_pwm = up_command(breakaway_index);
end

if isfinite(first_down_moving)
    stopped_after_moving = first_confirmed( ...
        down_moving(first_down_moving:end), ...
        false, ...
        confirmation_count);
    if isfinite(stopped_after_moving)
        dropout_index = first_down_moving + stopped_after_moving - 1;
        hold_index = dropout_index - 1;
        if hold_index >= first_down_moving
            hold_pwm = down_command(hold_index);
            dropout_pwm = down_command(dropout_index);
        end
    end
end

result = make_result(run_index, max(up_command), threshold);
result.UpBreakawayPwm = breakaway_pwm;
result.DownHoldPwm = hold_pwm;
result.DownDropoutPwm = dropout_pwm;
result.HysteresisPwm = breakaway_pwm - hold_pwm;
end

function threshold = movement_threshold( ...
    baseline_samples, one_step_output, noise_sigma_multiplier)
baseline_samples = double(baseline_samples(:));
baseline = median(baseline_samples);
sigma = 1.4826 * median(abs(baseline_samples - baseline));
noise = noise_sigma_multiplier * sigma;
movement = max([noise, one_step_output, eps]);

threshold = struct();
threshold.Baseline = baseline;
threshold.Sigma = sigma;
threshold.Noise = noise;
threshold.Movement = movement;
threshold.Stopped = abs(baseline) + movement;
end

function moving = is_moving(output, baseline, movement_threshold, direction)
moving = direction * (double(output(:)) - baseline) > movement_threshold;
end

function index = first_confirmed(values, target, confirmation_count)
values = logical(values(:)) == target;
index = NaN;

if numel(values) < confirmation_count
    return
end

for start_index = 1:(numel(values) - confirmation_count + 1)
    stop_index = start_index + confirmation_count - 1;
    if all(values(start_index:stop_index))
        index = start_index;
        return
    end
end
end

function result = make_result(run_index, peak_pwm, threshold)
result = struct();
result.Run = run_index;
result.PeakPwm = double(peak_pwm);
result.UpBreakawayPwm = NaN;
result.DownHoldPwm = NaN;
result.DownDropoutPwm = NaN;
result.HysteresisPwm = NaN;
result.BaselineOutput = threshold.Baseline;
result.BaselineSigma = threshold.Sigma;
result.NoiseThreshold = threshold.Noise;
result.MovementThreshold = threshold.Movement;
result.StoppedVelocityThreshold = threshold.Stopped;
end

function result = make_empty_result()
threshold = struct( ...
    "Baseline", NaN, ...
    "Sigma", NaN, ...
    "Noise", NaN, ...
    "Movement", NaN, ...
    "Stopped", NaN);
result = make_result(NaN, NaN, threshold);
end

function command_levels = build_command_levels(actuator_cfg, command_step_fraction)
command_span = double(core.calculate_actuator_command_span(actuator_cfg));
command_step = command_step_fraction * command_span;
raw_levels = double(actuator_cfg.lowerLimit):command_step:double(actuator_cfg.upperLimit);
raw_levels = [raw_levels, double(actuator_cfg.upperLimit)];
command_levels = unique( ...
    core.cast_actuator_command_values(actuator_cfg, raw_levels), ...
    "stable");
command_levels = command_levels(:);

if numel(command_levels) < 2
    error("Deadzone:InsufficientCommandLevels", ...
        "Deadzone discovery requires at least two command levels.");
end
end

function sigma_multiplier = comparison_sigma_multiplier(comparison_count)
reference_sigma = 3;
coverage = erf(reference_sigma / sqrt(2));
per_comparison_false_alarm = (1 - coverage) / comparison_count;
sigma_multiplier = sqrt(2) * erfinv(1 - 2 * per_comparison_false_alarm);
end

function value = median_finite(values)
values = double(values(:));
values = values(isfinite(values));

if isempty(values)
    value = NaN;
    return
end

value = median(values);
end
