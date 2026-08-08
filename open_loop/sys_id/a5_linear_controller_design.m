%% ========================================================================
%  LINEAR CONTROLLER
%  ========================================================================

cfg = core.build_cfg();
closed_loop_mcu_project_path = cfg.closedLoopMCUProject.path;

% basic check
system = tf(best_model);
if ~isstable(system)
    warning('❌ unstable model');
end
pidController = pidtune(system, 'PIDF');


% robustness check
loop = pidController * system;


[GM_dB, PM_deg, Ms] = local_loop_metrics(loop);
is_robust = isstable(feedback(loop, 1)) && GM_dB >= 6 && PM_deg >= 45 && Ms <= 2.0;


if is_robust
    disp('✅ CONTROLLER IS ROBUST: Ready to deploy on hardware.');
    fprintf('   Margins: GM = %.1fdB, PM = %.1f°, Ms = %.2f\n', GM_dB, PM_deg, Ms);
else
    warning('❌ CONTROLLER IS FRAGILE: High risk of hardware instability!');
    fprintf('   Current: GM = %.1fdB (Need >=6), PM = %.1f° (Need >=45), Ms = %.2f (Need <=2)\n', GM_dB, PM_deg, Ms);
end


% monte carlo robustness check
num_trials = 500;
failed_trials = 0;
tolerance = 0.15; % 15% system uncertainty

for i = 1:num_trials
    random_factor = 1 + (2*rand() - 1) * tolerance;
    
    % Perturb the entire transfer function object directly
    G_random = system * random_factor;
    
    % Evaluate loop metrics exactly like before
    randomLoop = pidController * G_random;
    [GM_dB, PM_deg, Ms] = local_loop_metrics(randomLoop);

    if ~isstable(feedback(randomLoop, 1)) || GM_dB < 6 || PM_deg < 45 || Ms > 2.0
        failed_trials = failed_trials + 1;
    end
end

if failed_trials == 0
    fprintf('✅ PASSED: Object-level Monte Carlo passed across all %d trials.\n', num_trials);
else
    warning('❌ FAILED: %d out of %d trials violated safety limits.\n', failed_trials, num_trials);
end

dm = diskmargin(loop);

% 2. Extract the critical robust boundaries
% dm.GainMargin gives the interval [lower_bound, upper_bound]
% dm.PhaseMargin gives the maximum allowed phase shift in degrees
gain_lower_dB = 20 * log10(dm.GainMargin(1));
gain_upper_dB = 20 * log10(dm.GainMargin(2));
phase_margin_deg = min(abs(dm.PhaseMargin(:)));

% 3. Programmatic Robustness Condition
% Pass criteria: Can handle at least -6dB to +6dB gain scale, and 40 degrees of phase shift
is_disk_robust = (gain_lower_dB <= -6) && (gain_upper_dB >= 6) && (phase_margin_deg >= 40);

if is_disk_robust
    fprintf('✅ DETERMINISTIC DISK MARGIN PASSED.\n');
    fprintf('   Simultaneous Safety Envelope: Gain [%.1f, %.1f] dB, Phase ±%.1f°\n', ...
            gain_lower_dB, gain_upper_dB, phase_margin_deg);
else
    warning('❌ DISK MARGIN FAILED: System is highly vulnerable to concurrent variations!');
    fprintf('   Current Envelope: Gain [%.1f, %.1f] dB, Phase ±%.1f°\n', ...
            gain_lower_dB, gain_upper_dB, phase_margin_deg);
end

if is_robust && failed_trials == 0 && is_disk_robust
    controller_codegen_path = build_pid_controller_codegen_path(closed_loop_mcu_project_path);
    controller_codegen = make_pid_controller_codegen_data(pidController, cfg);
    run_matlab_pid_controller_codegen(controller_codegen, controller_codegen_path);

    fprintf("Generated MATLAB Coder PID controller C sources in:\n");
    fprintf("  %s\n", char(controller_codegen_path));
else
    warning("ControllerCodegen:RobustnessChecksFailed", ...
        "Skipped PID controller code generation because one or more robustness checks failed.");
end

function [GM_dB, PM_deg, Ms] = local_loop_metrics(loop)
stability = feedback(1, loop);
margins = allmargin(loop);

if isempty(margins.GainMargin)
    GM_dB = -Inf;
else
    gainMargins_dB = abs(20 * log10(margins.GainMargin));
    gainMargins_dB = gainMargins_dB(~isnan(gainMargins_dB));
    if isempty(gainMargins_dB)
        GM_dB = -Inf;
    else
        GM_dB = min(gainMargins_dB);
    end
end

if isempty(margins.PhaseMargin)
    PM_deg = -Inf;
else
    phaseMargins = margins.PhaseMargin(~isnan(margins.PhaseMargin));
    if isempty(phaseMargins)
        PM_deg = -Inf;
    else
        PM_deg = min(phaseMargins);
    end
end

try
    Ms = norm(stability, inf);
catch
    Ms = Inf;
end
end

function codegenPath = build_pid_controller_codegen_path(closedLoopMcuProjectPath)
if exist(char(closedLoopMcuProjectPath), 'dir') ~= 7
    error("ControllerCodegen:MissingClosedLoopProject", ...
        "Closed-loop project path does not exist: %s", ...
        char(closedLoopMcuProjectPath));
end

codegenPath = fullfile( ...
    closedLoopMcuProjectPath, ...
    "src", ...
    "generated_pid_controller");
end

function controllerCodegen = make_pid_controller_codegen_data(pidController, cfg)
sampleRateHz = double(cfg.mcu.sampleRateHz);
validate_finite_scalar(sampleRateHz, "MCU sample rate");
if sampleRateHz <= 0
    error("ControllerCodegen:InvalidSampleRate", ...
        "MCU sample rate must be greater than zero.");
end

sampleTimeSeconds = 1 / sampleRateHz;
discreteController = make_discrete_controller(pidController, sampleTimeSeconds);
discreteControllerTf = tf(discreteController);
[numerator, denominator] = tfdata(discreteControllerTf, "v");

numerator = double(numerator(:).');
denominator = double(denominator(:).');
normalization = denominator(1);

validate_finite_vector(numerator, "controller numerator");
validate_finite_vector(denominator, "controller denominator");
validate_finite_scalar(normalization, "controller denominator leading term");

if normalization == 0
    error("ControllerCodegen:InvalidDenominator", ...
        "Controller denominator leading term must be nonzero.");
end

controllerCodegen = struct();
controllerCodegen.numerator = single(numerator ./ normalization);
controllerCodegen.denominator = single(denominator ./ normalization);
controllerCodegen.minimumOutput = single(cfg.actuator.lowerLimit);
controllerCodegen.maximumOutput = single(cfg.actuator.upperLimit);
controllerCodegen.sampleTimeSeconds = single(sampleTimeSeconds);

validate_finite_scalar(controllerCodegen.minimumOutput, "minimum output");
validate_finite_scalar(controllerCodegen.maximumOutput, "maximum output");
validate_finite_scalar(controllerCodegen.sampleTimeSeconds, "sample time");

if controllerCodegen.maximumOutput <= controllerCodegen.minimumOutput
    error("ControllerCodegen:InvalidOutputLimits", ...
        "Controller output maximum must be greater than minimum.");
end
end

function discreteController = make_discrete_controller(pidController, sampleTimeSeconds)
controllerSampleTime = double(pidController.Ts);
validate_finite_scalar(controllerSampleTime, "controller sample time");

if controllerSampleTime == 0
    discreteController = c2d(pidController, sampleTimeSeconds, "tustin");
    return
end

if controllerSampleTime < 0
    error("ControllerCodegen:InvalidControllerSampleTime", ...
        "Controller sample time must be continuous, fixed discrete, or equal to the MCU sample time.");
end

sampleTimeTolerance = max(eps(sampleTimeSeconds), 1e-12);
if abs(controllerSampleTime - sampleTimeSeconds) <= sampleTimeTolerance
    discreteController = pidController;
    return
end

discreteController = d2d(pidController, sampleTimeSeconds, "tustin");
end

function validate_finite_scalar(value, valueName)
if ~isscalar(value) || ~isfinite(value)
    error("ControllerCodegen:InvalidNumericValue", ...
        "%s must be a finite scalar.", ...
        char(valueName));
end
end

function validate_finite_vector(values, valueName)
if isempty(values) || any(~isfinite(values))
    error("ControllerCodegen:InvalidNumericVector", ...
        "%s must contain finite values.", ...
        char(valueName));
end
end

function run_matlab_pid_controller_codegen(controllerCodegen, codegenPath)
if exist(char(codegenPath), 'dir') ~= 7
    mkdir(char(codegenPath));
else
    rmdir(char(codegenPath), "s");
    mkdir(char(codegenPath));
end

entryPointFolder = write_codegen_entry_point_source();
previousPath = path;
pathCleanup = onCleanup(@() path(previousPath));
folderCleanup = onCleanup(@() remove_codegen_work_folder(entryPointFolder));
addpath(char(entryPointFolder));

coderCfg = coder.config("lib");
coderCfg.TargetLang = "C";
coderCfg.GenCodeOnly = true;
coderCfg.GenerateExampleMain = "DoNotGenerate";
coderCfg.HardwareImplementation.ProdHWDeviceType = ...
    "Generic->32-bit Embedded Processor";
coderCfg.HardwareImplementation.TargetHWDeviceType = ...
    "Generic->32-bit Embedded Processor";

codegen( ...
    "-config", ...
    coderCfg, ...
    "pid_controller_codegen_step", ...
    "-args", ...
    { ...
    single(0), ...
    single(0), ...
    coder.Constant(controllerCodegen.numerator), ...
    coder.Constant(controllerCodegen.denominator), ...
    coder.Constant(controllerCodegen.minimumOutput), ...
    coder.Constant(controllerCodegen.maximumOutput) ...
    }, ...
    "-d", ...
    char(codegenPath));

remove_codegen_host_interface_artifacts(codegenPath);

clear pathCleanup folderCleanup
end

function entryPointFolder = write_codegen_entry_point_source()
entryPointFolder = string(tempname);
mkdir(char(entryPointFolder));

entryPointPath = fullfile(entryPointFolder, "pid_controller_codegen_step.m");
fileId = fopen(char(entryPointPath), "w");
if fileId < 0
    error("ControllerCodegen:EntryPointOpenFailed", ...
        "Could not create temporary MATLAB Coder entry point: %s", ...
        char(entryPointPath));
end

cleanup = onCleanup(@() fclose(fileId));
sourceLines = [
    "function output = pid_controller_codegen_step( ..."
    "    reference, velocity, numerator, denominator, minimumOutput, maximumOutput)"
    "%#codegen"
    "errorSignal = reference - velocity;"
    ""
    "persistent controllerState"
    "stateLength = max(numel(numerator), numel(denominator)) - 1;"
    "if isempty(controllerState)"
    "    controllerState = zeros(stateLength, 1, ""like"", errorSignal);"
    "end"
    ""
    "[rawOutput, controllerState] = filter( ..."
    "    numerator, ..."
    "    denominator, ..."
    "    errorSignal, ..."
    "    controllerState);"
    ""
    "output = min(max(rawOutput, minimumOutput), maximumOutput);"
    "end"
    ];

for lineIndex = 1:numel(sourceLines)
    fprintf(fileId, "%s\n", char(sourceLines(lineIndex)));
end

clear cleanup
end

function remove_codegen_work_folder(workFolder)
if exist(char(workFolder), "dir") == 7
    rmdir(char(workFolder), "s");
end
end

function remove_codegen_host_interface_artifacts(codegenPath)
hostArtifactPaths = [
    fullfile(codegenPath, "examples")
    fullfile(codegenPath, "interface")
    ];

for artifactIndex = 1:numel(hostArtifactPaths)
    artifactPath = hostArtifactPaths(artifactIndex);
    if exist(char(artifactPath), 'dir') == 7
        rmdir(char(artifactPath), "s");
    end
end
end
