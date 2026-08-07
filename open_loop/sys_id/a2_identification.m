%% ========================================================================
%  SYSTEM IDENTIFICATION PIPELINE
%  ========================================================================

clearvars -except training validation extrapolation tau bandwidth_hz input_delay estimated_order
clc; close all;

cfg = core.build_cfg();
protocol = core.build_firmware_protocol_contract(cfg.actuator);

% --- 1. Expected Dynamics (from system dynamics analysis) ---
% tau
% bandwidth_hz

% --- 2. Data Acquisition Timing ---
Ts = 1 / cfg.mcu.sampleRateHz;
phase_duration = 10;    % Duration of each individual experiment phase (seconds)
experiment_count = 5;
t_phase = 0:Ts:phase_duration-Ts; 
N_samples = length(t_phase);

% --- 3. Core Operating Envelope Limits (Safe Cruise Window for Training) ---
% We avoid the extreme bottom (stiction/dead-zone) and extreme top (saturation)
command_span = core.calculate_actuator_command_span(cfg.actuator);
u_min_op = round(cfg.actuator.lowerLimit + 0.25 * command_span);
u_max_op = round(cfg.actuator.lowerLimit + 0.85 * command_span);
u_mid_op = (u_min_op + u_max_op) / 2; % Operational midpoint (Cruise Speed)


%% ========================================================================
%  EXPERIMENT 1: TRAINING DATA (The Richest Asset - Multi-Level APRBS)
%  ========================================================================
% Objective: Maximum information density. Captures variations in both 
% amplitude limits and switching frequencies within the safe cruise window.
t_clock_train = 0.3 * tau;                
samples_per_clock_train = round(t_clock_train / Ts); 
num_bits_train = ceil(N_samples / samples_per_clock_train);

u_training = cell(experiment_count, 1);
for experiment_index = 1:experiment_count
    rng(100 + experiment_index); % Seed for training rich layout
    raw_amplitudes_train = u_min_op + (u_max_op - u_min_op) * rand(num_bits_train, 1);
    u_training_raw = repelem(raw_amplitudes_train, samples_per_clock_train);

    % Force integers for the 8-bit PWM microcontroller register
    u_training{experiment_index} = round(u_training_raw(1:N_samples)');
end


%% ========================================================================
%  EXPERIMENT 2: VALIDATION DATA (Independent Evidence - Continuous Chirp)
%  ========================================================================
% Objective: Test the model inside the same operating envelope, but with
% continuous trajectories and sweeping frequencies instead of sharp steps.
f_start_val = 0.1 * bandwidth_hz;       
f_end_val   = 3.0 * bandwidth_hz;       

% Continuous sine wave sweeping from low to high frequency
u_chirp_raw = chirp(t_phase, f_start_val, phase_duration, f_end_val, 'linear');

% Scale the chirp wave so it oscillates across the operating range
u_validation_raw = u_mid_op + u_chirp_raw * ((u_max_op - u_min_op) / 2);
u_validation = repmat({round(u_validation_raw)}, experiment_count, 1);


%% ========================================================================
%  EXPERIMENT 3: EXTRAPOLATION DATA (Controlled Boundary Push)
%  ========================================================================
% Objective: Push into the motor's extreme non-linear zones. 
% Low levels test static friction (stiction). High levels test voltage saturation.
u_min_extra = cfg.actuator.lowerLimit;
u_max_extra = cfg.actuator.upperLimit;

t_clock_extra = 0.5 * tau; % Slightly slower switching to prevent hardware thrashing
samples_per_clock_extra = round(t_clock_extra / Ts);
num_bits_extra = ceil(N_samples / samples_per_clock_extra);

u_extrapolation = cell(experiment_count, 1);
for experiment_index = 1:experiment_count
    rng(300 + experiment_index);
    raw_amplitudes_extra = u_min_extra + (u_max_extra - u_min_extra) * rand(num_bits_extra, 1);
    u_extrapolation_raw = repelem(raw_amplitudes_extra, samples_per_clock_extra);
    u_extrapolation{experiment_index} = round(u_extrapolation_raw(1:N_samples)');
end


%% ========================================================================
%  PHASE 4: CAPTURE DATA & SYNTHESIZE IDDATA OBJECTS
%  ========================================================================
training_y = cell(experiment_count, 1);
training_u = cell(experiment_count, 1);
training_t = cell(experiment_count, 1);

validation_y = cell(experiment_count, 1);
validation_u = cell(experiment_count, 1);
validation_t = cell(experiment_count, 1);

extrapolation_y = cell(experiment_count, 1);
extrapolation_u = cell(experiment_count, 1);
extrapolation_t = cell(experiment_count, 1);

for experiment_index = 1:experiment_count
    trainingRun = core.acquire_validated_run( ...
        cfg, protocol, core.cast_actuator_command_values(cfg.actuator, u_training{experiment_index}), ...
        sprintf("training %02d", experiment_index));
    validationRun = core.acquire_validated_run( ...
        cfg, protocol, core.cast_actuator_command_values(cfg.actuator, u_validation{experiment_index}), ...
        sprintf("validation %02d", experiment_index));
    extrapolationRun = core.acquire_validated_run( ...
        cfg, protocol, core.cast_actuator_command_values(cfg.actuator, u_extrapolation{experiment_index}), ...
        sprintf("extrapolation %02d", experiment_index));

    training_y{experiment_index} = double(trainingRun.y(:));
    validation_y{experiment_index} = double(validationRun.y(:));
    extrapolation_y{experiment_index} = double(extrapolationRun.y(:));

    training_u{experiment_index} = double(trainingRun.u(:));
    validation_u{experiment_index} = double(validationRun.u(:));
    extrapolation_u{experiment_index} = double(extrapolationRun.u(:));

    training_t{experiment_index} = double(trainingRun.t(:));
    validation_t{experiment_index} = double(validationRun.t(:));
    extrapolation_t{experiment_index} = double(extrapolationRun.t(:));

    training_t{experiment_index} = (training_t{experiment_index} - training_t{experiment_index}(1)) * 1e-6;
    validation_t{experiment_index} = (validation_t{experiment_index} - validation_t{experiment_index}(1)) * 1e-6;
    extrapolation_t{experiment_index} = (extrapolation_t{experiment_index} - extrapolation_t{experiment_index}(1)) * 1e-6;
end

% Format into the final IDDATA targets
training = iddata(training_y, training_u, Ts, 'Name', 'Training');
validation = iddata(validation_y, validation_u, Ts, 'Name', 'Validation');
extrapolation = iddata(extrapolation_y, extrapolation_u, Ts, 'Name', 'Extrapolation');

inputName = {char(cfg.actuator.name)};
outputName = {char(cfg.output.name)};
inputUnit = {char(cfg.actuator.units)};
outputUnit = {char(cfg.output.units)};

identificationDataSets = {training, validation, extrapolation};
experimentNamePrefixes = ["training", "validation", "extrapolation"];

for dataSetIndex = 1:numel(identificationDataSets)
    currentDataSet = identificationDataSets{dataSetIndex};
    currentDataSet.InputName = inputName;
    currentDataSet.OutputName = outputName;
    currentDataSet.InputUnit = inputUnit;
    currentDataSet.OutputUnit = outputUnit;
    currentDataSet.TimeUnit = 'seconds';
    currentDataSet.ExperimentName = cellstr(compose( ...
        "%s_%02d", ...
        experimentNamePrefixes(dataSetIndex), ...
        1:experiment_count));
    identificationDataSets{dataSetIndex} = currentDataSet;
end

[training, validation, extrapolation] = identificationDataSets{:};

save(core.build_project_data_path(), "training", "validation", "extrapolation");


%% ========================================================================
%  VISUALIZATION CANVAS
%  =======================================================================
figure('Name', 'Identification Profile Canvas', 'NumberTitle', 'off');

subplot(3,1,1);
for experiment_index = 1:experiment_count
    plot(training_t{experiment_index}, training_u{experiment_index}, 'b', 'LineWidth', 1.2); hold on;
    plot(training_t{experiment_index}, training_y{experiment_index}, 'Color', [0.5 0.5 0.5]);
end
yline([u_min_op, u_max_op], '--r', 'Normal Op Bounds');
title('1. Training Dataset (Richest Asset: Multi-Level APRBS inside Cruise Envelope)'); ylabel('PWM / Velocity'); grid on;

subplot(3,1,2);
for experiment_index = 1:experiment_count
    plot(validation_t{experiment_index}, validation_u{experiment_index}, 'g', 'LineWidth', 1.2); hold on;
    plot(validation_t{experiment_index}, validation_y{experiment_index}, 'Color', [0.5 0.5 0.5]);
end
yline([u_min_op, u_max_op], '--r', 'Normal Op Bounds');
title('2. Validation Dataset (Independent Evidence: Swept Chirp inside Cruise Envelope)'); ylabel('PWM / Velocity'); grid on;

subplot(3,1,3);
for experiment_index = 1:experiment_count
    plot(extrapolation_t{experiment_index}, extrapolation_u{experiment_index}, 'm', 'LineWidth', 1.2); hold on;
    plot(extrapolation_t{experiment_index}, extrapolation_y{experiment_index}, 'Color', [0.5 0.5 0.5]);
end
yline([u_min_op, u_max_op], '--r', 'Cruise Boundaries');
yline([u_min_extra, u_max_extra], ':k', 'Absolute Hardware Limits');
title('3. Extrapolation Dataset (Stress Test: Low-Stiction & High-Saturation Regions)'); xlabel('Time (seconds)'); ylabel('PWM / Velocity'); grid on;
