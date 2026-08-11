%% ========================================================================
%  SYSTEM DYNAMICS EXPLORATION
%  ========================================================================
clear; 
clc; 
close all;

% --- 1. Define Experiment Timeline & Actuator Constraints ---
cfg = core.ProjectConfig.build_cfg();
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

Ts = 1 / cfg.mcu.sampleRateHz;
total_duration = 6.0;   % conservative first-pass step test
t_step_start = 1.0;     % baseline window before step
t_total = 0:Ts:total_duration-Ts;
N_samples = length(t_total);

% TODO: Make the step baseline an explicit rest-command config value. The
% actuator lower limit is not necessarily the physical rest command.
u_baseline = cfg.actuator.lowerLimit;
u_max = cfg.actuator.upperLimit;
u_delta = u_max - u_baseline;

if u_delta == 0
    error("SystemDynamics:ZeroInputStep", ...
        "Actuator lower and upper limits must differ for a step-response experiment.");
end

input_label = sprintf('%s (%s)', ...
    char(string(cfg.actuator.name)), ...
    char(string(cfg.actuator.units)));
output_label = sprintf('%s (%s)', ...
    char(string(cfg.output.name)), ...
    char(string(cfg.output.units)));

%% ========================================================================
%  PHASE 1: GENERATE THE PLANT STEP INPUT SIGNAL
%  ========================================================================
u_step = ones(size(t_total)) * u_baseline;
u_step(t_total >= t_step_start) = u_max; 
appliedInput = core.ActuatorInput.cast_actuator_input_values(cfg.actuator, u_step);

%% ========================================================================
%  PHASE 2: REAL HARDWARE RAW ARRAYS (RAW & NOISY)
%  ========================================================================
rawRun = core.RunAcquisition.acquire_validated_run(cfg, protocol, appliedInput, "system dynamics step");

%% ========================================================================
%  PHASE 3: MATHEMATICAL PARAMETER OPTIMIZATION (NO FILTERS)
%  ========================================================================
% Ensure vectors are column format for mathematical processing
t_data = double(rawRun.t(:));
t_data = (t_data - t_data(1)) * 1e-6;
y_data = double(rawRun.y(:));

% 1. Extract structural constants directly from the data limits
idx_pre_step = find(t_data < t_step_start);
y_initial = mean(y_data(idx_pre_step));

idx_steady_state = round(N_samples * 0.90):N_samples;
y_final = mean(y_data(idx_steady_state));
y_delta = y_final - y_initial;

% Estimate baseline parameters to kick off the optimizer solver loop
initial_gain_guess = y_delta / u_delta;
initial_delay_guess = 0.05; % Guessing 50ms of dead time
initial_tau_guess = 0.2;     % Guessing 200ms time constant

% 2. Define the analytical First-Order Plus Dead-Time (FOPDT) curve equation
% x(1) = Gain (K), x(2) = InputDelay (L), x(3) = constrained Tau fraction.
fit_limits = make_fopdt_fit_limits(Ts, total_duration, t_step_start);
fopdt_model = @(x, t) constrained_fopdt_model( ...
    x, ...
    t, ...
    y_initial, ...
    u_delta, ...
    t_step_start, ...
    fit_limits);

% 3. Set mathematical boundaries to prevent unstable solver divergence
% Bounds format:  [ Gain,  InputDelay,  TauFraction ]
observed_output_span = max(y_data) - min(y_data);
safe_input_span = max(abs(u_delta), eps);
max_gain_magnitude = max([ ...
    10.0, ...
    20 * abs(initial_gain_guess), ...
    20 * observed_output_span / safe_input_span]);
initial_guesses = constrained_fopdt_initial_guess( ...
    initial_gain_guess, ...
    initial_delay_guess, ...
    initial_tau_guess, ...
    fit_limits);
lower_bounds = [ -max_gain_magnitude, 0.0, 0.0 ];
upper_bounds = [  max_gain_magnitude, fit_limits.MaximumInputDelay, 1.0 ];

% Disable text output flags from the optimization solver loop
options = optimoptions('lsqcurvefit', 'Display', 'off');

% 4. Execute the optimization fit solver directly against the raw noise vectors
[fitted_fit_variables, ~] = lsqcurvefit(fopdt_model, initial_guesses, ...
    t_data, y_data, lower_bounds, upper_bounds, options);

% Unpack the fitted parameters
fitted_parameters = constrained_fopdt_parameters(fitted_fit_variables, fit_limits);
gain = fitted_parameters.Gain;
input_delay = fitted_parameters.InputDelay;
tau = fitted_parameters.Tau;
y_fit_curve = fopdt_model(fitted_fit_variables, t_data);
fit_quality = validate_fopdt_tau_fit( ...
    t_data, ...
    y_data, ...
    y_fit_curve, ...
    idx_pre_step, ...
    y_delta, ...
    input_delay, ...
    tau, ...
    Ts, ...
    t_step_start, ...
    total_duration, ...
    fit_limits);
settling_time = input_delay + 4 * tau;
bandwidth_hz = 1 / (2 * pi * tau);

%% ========================================================================
%  PHASE 4: PRINT FITTED PARAMS
%  ========================================================================
fprintf('\n===================================================\n');
fprintf('          FITTED PLANT DYNAMICS PARAMETERS          \n');
fprintf('          FOPDT FIT TO RAW STEP RESPONSE            \n');
fprintf('===================================================\n');
fprintf('Static gain estimate : %.4f %s per %s\n', ...
    gain, cfg.output.units, cfg.actuator.units);
fprintf('Input delay estimate : %.4f seconds\n', input_delay);
fprintf('Time constant estimate: %.4f seconds\n', tau);
fprintf('Settling time estimate: %.4f seconds (delay + 4*tau)\n', settling_time);
fprintf('Bandwidth estimate   : %.2f Hz\n', bandwidth_hz);
fprintf('Fit R-squared        : %.3f\n', fit_quality.RSquared);
fprintf('Fit normalized RMSE  : %.3f of step response\n', fit_quality.NormalizedRmse);
fprintf('Response/noise ratio : %.2fx\n', fit_quality.ResponseSnr);
fprintf('Captured tau coverage: %.2f time constants\n', fit_quality.TauCoverage);
fprintf('FOPDT fit constraints: tau >= %.4f s, delay <= %.4f s\n', ...
    fit_limits.MinimumTau, fit_limits.MaximumInputDelay);
fprintf('===================================================\n\n');

%% ========================================================================
%  PHASE 5: GRAPHICAL VERIFICATION SHEET
%  ========================================================================
figure('Name', 'Unfiltered FOPDT Curve Fit Explorer', 'NumberTitle', 'off');

% Plot the absolute raw output data points
yyaxis left;
rawOutputLine = plot(t_data, y_data, 'Color', [0.7 0.7 0.7], 'LineWidth', 0.8); hold on;

% Plot the fitted model path through the noise cloud
fitLine = plot(t_data, y_fit_curve, 'r', 'LineWidth', 2.5);

% Plot fitted timeline landmarks
t_intersection = t_step_start + input_delay;
delayMarker = plot(t_intersection, y_initial, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
xline(t_step_start, '--b', 'Step Sent');
xline(t_intersection, '-k', 'Fitted InputDelay End');
xline(t_intersection + tau, '--g', 'Fitted Tau Marker');
ylabel(output_label);

yyaxis right;
inputLine = stairs(t_data, double(rawRun.u(:)), 'b', 'LineWidth', 1.2);
ylabel(input_label);

title('Plant FOPDT Parameter Fit');
xlabel('Time (seconds)'); grid on;
legend([rawOutputLine, fitLine, delayMarker, inputLine], ...
       'Raw Unfiltered Output Data', 'Fitted FOPDT Response', ...
       'Fitted Delay Start', 'Applied Input', 'Location', 'best');

%% ========================================================================
%  PHASE 6: RESIDUAL AND NORMALIZED STEP DIAGNOSTICS
%  ========================================================================
y_residual = y_data - y_fit_curve;
response_scale = max(abs(y_delta), eps);
normalized_output = (y_data - y_initial) / response_scale;
normalized_fit = (y_fit_curve - y_initial) / response_scale;
normalized_input = (double(rawRun.u(:)) - u_baseline) / u_delta;

figure('Name', 'FOPDT Step Response Diagnostics', 'NumberTitle', 'off');
tiledlayout(3, 1);

nexttile;
plot(t_data, normalized_output, 'Color', [0.7 0.7 0.7], 'LineWidth', 0.8); hold on;
plot(t_data, normalized_fit, 'r', 'LineWidth', 2.0);
stairs(t_data, normalized_input, 'b', 'LineWidth', 1.0);
xline(t_step_start, '--k', 'Step Sent');
title('Normalized Step Response');
ylabel('Normalized value');
grid on;
legend('Output', 'FOPDT Fit', 'Input', 'Location', 'best');

nexttile;
plot(t_data, y_residual, 'k', 'LineWidth', 0.8);
yline(0, ':');
title('FOPDT Residual vs Time');
ylabel(sprintf('Residual (%s)', cfg.output.units));
grid on;

nexttile;
histogram(y_residual);
title('FOPDT Residual Distribution');
xlabel(sprintf('Residual (%s)', cfg.output.units));
ylabel('Sample count');
grid on;

function limits = make_fopdt_fit_limits(Ts, totalDuration, stepStartTime)
minimumTauSamples = 3;
minimumTauCoverage = 2.5;
responseWindow = totalDuration - stepStartTime;
minimumTau = minimumTauSamples * Ts;
maximumInputDelay = responseWindow - minimumTauCoverage * minimumTau;

if ~isfinite(responseWindow) || responseWindow <= 0
    error("SystemDynamics:InvalidStepWindow", ...
        "Step start time must leave a positive post-step response window.");
end

if maximumInputDelay <= 0
    error("SystemDynamics:StepWindowTooShort", ...
        "Post-step response window %.4f s is too short to fit tau with %.1f samples and %.1f time constants of coverage.", ...
        responseWindow, ...
        minimumTauSamples, ...
        minimumTauCoverage);
end

limits = struct( ...
    "MinimumTauSamples", minimumTauSamples, ...
    "MinimumTauCoverage", minimumTauCoverage, ...
    "MinimumTau", minimumTau, ...
    "ResponseWindow", responseWindow, ...
    "MaximumInputDelay", maximumInputDelay);
end

function fitVariables = constrained_fopdt_initial_guess( ...
    gainGuess, delayGuess, tauGuess, limits)
delayGuess = min(max(double(delayGuess), 0), limits.MaximumInputDelay);
tauMaximum = maximum_tau_for_delay(delayGuess, limits);
tauGuess = min(max(double(tauGuess), limits.MinimumTau), tauMaximum);
tauSpan = tauMaximum - limits.MinimumTau;

if tauSpan <= eps
    tauFraction = 0;
else
    tauFraction = (tauGuess - limits.MinimumTau) / tauSpan;
end

fitVariables = [gainGuess, delayGuess, tauFraction];
end

function yFit = constrained_fopdt_model( ...
    fitVariables, t, yInitial, uDelta, stepStartTime, limits)
parameters = constrained_fopdt_parameters(fitVariables, limits);
yFit = yInitial + parameters.Gain * uDelta .* ...
    (1 - exp(-max(0, t - stepStartTime - parameters.InputDelay) / parameters.Tau));
end

function parameters = constrained_fopdt_parameters(fitVariables, limits)
gain = fitVariables(1);
inputDelay = min(max(fitVariables(2), 0), limits.MaximumInputDelay);
tauFraction = min(max(fitVariables(3), 0), 1);
tauMaximum = maximum_tau_for_delay(inputDelay, limits);
tau = limits.MinimumTau + tauFraction * (tauMaximum - limits.MinimumTau);

parameters = struct( ...
    "Gain", gain, ...
    "InputDelay", inputDelay, ...
    "Tau", tau);
end

function tauMaximum = maximum_tau_for_delay(inputDelay, limits)
remainingResponseWindow = limits.ResponseWindow - inputDelay;
tauMaximum = remainingResponseWindow / limits.MinimumTauCoverage;
tauMaximum = max(limits.MinimumTau, tauMaximum);
end

function fitQuality = validate_fopdt_tau_fit( ...
    tData, yData, yFit, preStepIndices, yDelta, inputDelay, tau, Ts, ...
    stepStartTime, totalDuration, fitLimits)
minimumResponseSnr = 5;
minimumRSquared = 0.70;
maximumNormalizedRmse = 0.35;

if isempty(preStepIndices)
    error("SystemDynamics:MissingBaselineWindow", ...
        "Step response fit needs at least one pre-step baseline sample.");
end

if any(~isfinite([inputDelay, tau])) || tau <= 0 || inputDelay < 0
    error("SystemDynamics:InvalidFittedDynamics", ...
        "Fitted input delay and tau must be finite positive dynamics.");
end

finiteMask = isfinite(tData(:)) & isfinite(yData(:)) & isfinite(yFit(:));
if nnz(finiteMask) < 3
    error("SystemDynamics:InvalidFitData", ...
        "FOPDT fit quality needs at least three finite samples.");
end

yDataFinite = yData(finiteMask);
yFitFinite = yFit(finiteMask);
residual = yDataFinite - yFitFinite;
responseMagnitude = abs(double(yDelta));
preStepNoiseSigma = robust_sigma(yData(preStepIndices));
responseSnr = responseMagnitude / max(preStepNoiseSigma, eps);
rmse = sqrt(mean(residual .^ 2));
normalizedRmse = rmse / max(responseMagnitude, eps);
totalSumSquares = sum((yDataFinite - mean(yDataFinite)) .^ 2);
residualSumSquares = sum(residual .^ 2);
rSquared = 1 - residualSumSquares / max(totalSumSquares, eps);
tauSampleCount = tau / Ts;
availableResponseTime = totalDuration - stepStartTime - inputDelay;
tauCoverage = availableResponseTime / tau;

fitQuality = struct( ...
    "RSquared", rSquared, ...
    "NormalizedRmse", normalizedRmse, ...
    "ResponseSnr", responseSnr, ...
    "TauSampleCount", tauSampleCount, ...
    "TauCoverage", tauCoverage);

if responseMagnitude <= eps
    error("SystemDynamics:StepResponseTooSmall", ...
        "Step response is too small to estimate tau. Check actuator baseline/max or increase excitation.");
end

if responseSnr < minimumResponseSnr
    error("SystemDynamics:StepResponseTooNoisy", ...
        "Step response/noise ratio is %.2fx; need at least %.2fx for a trustworthy tau.", ...
        responseSnr, ...
        minimumResponseSnr);
end

if tauSampleCount < fitLimits.MinimumTauSamples
    error("SystemDynamics:TauUnderSampled", ...
        "Fitted tau spans %.2f samples; need at least %.2f samples. Increase sample rate or treat this fit as unresolved.", ...
        tauSampleCount, ...
        fitLimits.MinimumTauSamples);
end

if tauCoverage < fitLimits.MinimumTauCoverage
    error("SystemDynamics:TauWindowTooShort", ...
        "Post-delay data covers %.2f fitted time constants; need at least %.2f. Increase total_duration and rerun a0.", ...
        tauCoverage, ...
        fitLimits.MinimumTauCoverage);
end

if rSquared < minimumRSquared || normalizedRmse > maximumNormalizedRmse
    error("SystemDynamics:PoorFopdtFit", ...
        "FOPDT fit quality is insufficient for tau: R^2 %.3f, normalized RMSE %.3f. Inspect the step response before continuing.", ...
        rSquared, ...
        normalizedRmse);
end
end

function sigma = robust_sigma(values)
values = double(values(:));
values = values(isfinite(values));

if numel(values) < 2
    sigma = 0;
    return
end

medianValue = median(values);
sigma = 1.4826 * median(abs(values - medianValue));

if sigma <= eps
    sigma = std(values, 0);
end
end
