%% ========================================================================
%  SYSTEM IDENTIFICATION EXPERIMENTS
%  ========================================================================


% --- 1. Expected dynamics from system dynamics analysis ---
dynamicsTauSeconds = double(systemDynamics.Tau);
dynamicsBandwidthHz = double(systemDynamics.BandwidthHz);

% --- 2. Data Acquisition Timing ---
Ts = 1 / cfg.mcu.sampleRateHz;
phase_duration = 10;    % Duration of each individual experiment phase (seconds)
experiment_count = 5;
t_phase = 0:Ts:phase_duration-Ts; 
N_samples = length(t_phase);
validate_identification_dynamics(dynamicsTauSeconds, dynamicsBandwidthHz, Ts);

% --- 3. Core Operating Envelope Limits ---
% Keep training away from hard input endpoints where many plants are nonlinear.
input_span = core.ActuatorInput.calculate_actuator_input_span(cfg.actuator);
u_min_op = double(cfg.actuator.lowerLimit) + 0.25 * input_span;
u_max_op = double(cfg.actuator.lowerLimit) + 0.85 * input_span;
u_mid_op = (u_min_op + u_max_op) / 2;


%% ========================================================================
%  EXPERIMENT 1: TRAINING DATA (The Richest Asset - Multi-Level APRBS)
%  ========================================================================
% Objective: Maximum information density. Captures variations in both 
% amplitude limits and switching frequencies within the safe cruise window.
t_clock_train = 0.3 * dynamicsTauSeconds;
samples_per_clock_train = clock_sample_count(t_clock_train, Ts, "training APRBS");
num_bits_train = ceil(N_samples / samples_per_clock_train);

u_training = cell(experiment_count, 1);
for experiment_index = 1:experiment_count
    rng(100 + experiment_index); % Seed for training rich layout
    raw_amplitudes_train = u_min_op + (u_max_op - u_min_op) * rand(num_bits_train, 1);
    u_training_raw = repelem(raw_amplitudes_train, samples_per_clock_train);
    u_training{experiment_index} = core.ActuatorInput.cast_actuator_input_values( ...
        cfg.actuator, ...
        u_training_raw(1:N_samples));
end


%% ========================================================================
%  EXPERIMENT 2: VALIDATION DATA (Independent Evidence - Continuous Chirp)
%  ========================================================================
% Objective: Test the model inside the same operating envelope, but with
% continuous trajectories and sweeping frequencies instead of sharp steps.
f_start_val = 0.1 * dynamicsBandwidthHz;
f_end_val = 3.0 * dynamicsBandwidthHz;

% Continuous sine wave sweeping from low to high frequency
u_chirp_raw = chirp(t_phase, f_start_val, phase_duration, f_end_val, 'linear');

% Scale the chirp wave so it oscillates across the operating range
u_validation_raw = u_mid_op + u_chirp_raw * ((u_max_op - u_min_op) / 2);
u_validation_input = core.ActuatorInput.cast_actuator_input_values(cfg.actuator, u_validation_raw);
u_validation = repmat({u_validation_input}, experiment_count, 1);


%% ========================================================================
%  EXPERIMENT 3: EXTRAPOLATION DATA (Controlled Boundary Push)
%  ========================================================================
% Objective: Push outside the normal operating envelope without exceeding
% configured actuator limits.
u_min_extra = cfg.actuator.lowerLimit;
u_max_extra = cfg.actuator.upperLimit;

t_clock_extra = 0.5 * dynamicsTauSeconds;
samples_per_clock_extra = clock_sample_count(t_clock_extra, Ts, "extrapolation APRBS");
num_bits_extra = ceil(N_samples / samples_per_clock_extra);

u_extrapolation = cell(experiment_count, 1);
for experiment_index = 1:experiment_count
    rng(300 + experiment_index);
    raw_amplitudes_extra = u_min_extra + (u_max_extra - u_min_extra) * rand(num_bits_extra, 1);
    u_extrapolation_raw = repelem(raw_amplitudes_extra, samples_per_clock_extra);
    u_extrapolation{experiment_index} = core.ActuatorInput.cast_actuator_input_values( ...
        cfg.actuator, ...
        u_extrapolation_raw(1:N_samples));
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
    trainingRun = core.RunAcquisition.acquire_validated_run( ...
        cfg, protocol, core.ActuatorInput.cast_actuator_input_values(cfg.actuator, u_training{experiment_index}), ...
        sprintf("training %02d", experiment_index));
    validationRun = core.RunAcquisition.acquire_validated_run( ...
        cfg, protocol, core.ActuatorInput.cast_actuator_input_values(cfg.actuator, u_validation{experiment_index}), ...
        sprintf("validation %02d", experiment_index));
    extrapolationRun = core.RunAcquisition.acquire_validated_run( ...
        cfg, protocol, core.ActuatorInput.cast_actuator_input_values(cfg.actuator, u_extrapolation{experiment_index}), ...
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
title('1. Training Dataset: Multi-Level APRBS Inside Operating Envelope');
ylabel('Input / output');
grid on;

subplot(3,1,2);
for experiment_index = 1:experiment_count
    plot(validation_t{experiment_index}, validation_u{experiment_index}, 'g', 'LineWidth', 1.2); hold on;
    plot(validation_t{experiment_index}, validation_y{experiment_index}, 'Color', [0.5 0.5 0.5]);
end
yline([u_min_op, u_max_op], '--r', 'Normal Op Bounds');
title('2. Validation Dataset: Swept Chirp Inside Operating Envelope');
ylabel('Input / output');
grid on;

subplot(3,1,3);
for experiment_index = 1:experiment_count
    plot(extrapolation_t{experiment_index}, extrapolation_u{experiment_index}, 'm', 'LineWidth', 1.2); hold on;
    plot(extrapolation_t{experiment_index}, extrapolation_y{experiment_index}, 'Color', [0.5 0.5 0.5]);
end
yline([u_min_op, u_max_op], '--r', 'Operating Bounds');
yline([u_min_extra, u_max_extra], ':k', 'Absolute Hardware Limits');
title('3. Extrapolation Dataset: Configured Input-Limit Stress Test');
xlabel('Time (seconds)');
ylabel('Input / output');
grid on;

function validate_identification_dynamics(tauSeconds, bandwidthHz, sampleTimeSeconds)
minimumTauSamples = 3;

if ~isfinite(double(tauSeconds)) || double(tauSeconds) <= 0
    error("Identification:InvalidTau", ...
        "Fitted tau must be finite and positive before generating identification experiments.");
end

if ~isfinite(double(bandwidthHz)) || double(bandwidthHz) <= 0
    error("Identification:InvalidBandwidth", ...
        "Fitted system dynamics bandwidth must be finite and positive before generating identification experiments.");
end

if double(tauSeconds) / double(sampleTimeSeconds) < minimumTauSamples
    error("Identification:TauUnderSampled", ...
        "Fitted tau spans %.2f samples; need at least %.2f. Rerun system dynamics at a higher sample rate or inspect the fit.", ...
        double(tauSeconds) / double(sampleTimeSeconds), ...
        minimumTauSamples);
end
end

function sampleCount = clock_sample_count(clockSeconds, sampleTimeSeconds, clockName)
if ~isfinite(double(clockSeconds)) || double(clockSeconds) <= 0
    error("Identification:InvalidClockDuration", ...
        "%s clock duration must be finite and positive.", ...
        clockName);
end

sampleCount = round(double(clockSeconds) / double(sampleTimeSeconds));
if sampleCount < 1
    error("Identification:ClockUnderSampled", ...
        "%s clock duration %.6g s is shorter than one sample %.6g s.", ...
        clockName, ...
        clockSeconds, ...
        sampleTimeSeconds);
end
end
