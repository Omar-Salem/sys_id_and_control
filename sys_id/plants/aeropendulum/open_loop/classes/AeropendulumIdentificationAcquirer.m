classdef AeropendulumIdentificationAcquirer
    properties (Access = private)
        Config
        Protocol
        Selection
        SystemDynamics
        AcquireRun
    end
    methods
        function obj = AeropendulumIdentificationAcquirer(cfg, protocol, selection, systemDynamics, acquireRun)
            arguments
                cfg struct
                protocol struct
                selection struct
                systemDynamics struct
                acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
            end
            obj.Config = cfg;
            obj.Protocol = protocol;
            obj.Selection = selection;
            obj.SystemDynamics = systemDynamics;
            obj.AcquireRun = acquireRun;
        end
        function identification = run(obj, outputPath)
            cfg = obj.Config;
            protocol = obj.Protocol;
            selection = obj.Selection;
            profile = build_profile(cfg, obj.SystemDynamics);
            inputLimits = double(signals.ActuatorInput.configured_input_limits(cfg.actuators));
            commandLimits = [selection.BaselineCommandUs, ...
                min(selection.CommandUs, max(inputLimits))];
            maximumRestSpanDegrees = cfg.validation.movementDiscovery.maximumRestSpanDegrees;
            validateattributes(maximumRestSpanDegrees, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            commands = unique(round(commandLimits(1) + ...
                profile.CommandFractions * diff(commandLimits)));
            if numel(commands) < 3 || any(commands <= commandLimits(1)) || ...
                    any(commands > commandLimits(2))
                error("AeropendulumIdentification:InvalidCommands", ...
                    "At least three distinct nonzero pulse levels within the safe bound are required.");
            end
            profile.CommandsUs = commands;
            captures = cell(numel(commands), 3);
            save(outputPath, "cfg", "profile", "selection", "commands", ...
                "captures", "-append");
            fprintf("Independent pulses: %.0f to %.0f us; excursion limit %.1f deg.\n", ...
                commands(1), commands(end), selection.MaximumExcursionFromHangingDegrees);
            fprintf("Measured tau %.3f s: pulse durations %.3f / %.3f / %.3f s; rest %.3f s.\n", ...
                profile.TauSeconds, profile.PulseDurationsSeconds, profile.RestDurationSeconds);
            fprintf("Captures are checked AFTER acquisition; this is not a live angle interlock.\n");
            for levelIndex = 1:numel(commands)
                for splitIndex = 1:3
                    runName = sprintf("aeropendulum level %d split %d", levelIndex, splitIndex);
                    command = build_pulse(cfg, commandLimits(1), commands(levelIndex), ...
                        profile.PulseSampleCounts(splitIndex), profile.RestSampleCount);
                    rawRun = obj.AcquireRun( ...
                        cfg, protocol, command, runName);
                    captures{levelIndex, splitIndex} = rawRun;
                    save(outputPath, "captures", "-append");
                    acquisition.RunValidator.validate_output_sanity( ...
                        rawRun, runName, cfg.validation.outputSanity);
                    check_capture(rawRun, profile.RestSampleCount, maximumRestSpanDegrees, selection);
                end
            end
            training = build_dataset(captures(:, 1), cfg);
            validation = build_dataset(captures(:, 2), cfg);
            test = build_dataset(captures(:, 3), cfg);
            coverage = report_coverage(training, validation);
            testAngles = vertcat(test.OutputData{:});
            coverage.TestAngleRangeRadians = [min(testAngles), max(testAngles)];
            save(outputPath, "training", "validation", "test", "coverage", "-append");

            identification = struct('Training', training, 'Validation', validation, ...
                'Test', test, 'Coverage', coverage, 'CommandLimits', commandLimits, ...
                'Commands', commands, 'RawRuns', {captures}, 'Profile', profile);
        end
    end
end

function profile = build_profile(cfg, systemDynamics)
fs = double(cfg.mcu.sampleRateHz);
tau = double(systemDynamics.Tau);
validateattributes(fs, {'numeric'}, {'scalar', 'finite', 'positive'});
validateattributes(tau, {'numeric'}, {'scalar', 'finite', 'positive'});
if tau * fs < 3
    error('Identification:TauUnderSampled', ...
        'Measured tau spans fewer than three samples. Increase the acquisition sample rate.');
end
% Four decay time constants leave less than 2% of the initial amplitude.
pulseCounts = ceil([4 3 2] * tau * fs);
restCount = ceil(4 * tau * fs);
profile = struct('TauSeconds', tau, ...
    'TimingBasis', "Measured passive free-decay amplitude time constant", ...
    'SampleTimeSeconds', 1/fs, 'PulseDurationsSeconds', pulseCounts/fs, ...
    'PulseSampleCounts', pulseCounts, 'RestDurationSeconds', restCount/fs, ...
    'RestSampleCount', restCount, 'CommandFractions', [.35; .65; 1]);
end

function command = build_pulse(cfg, baseline, level, pulseCount, restCount)
command = [repmat(baseline, restCount, 1); ...
    repmat(level, pulseCount, 1); repmat(baseline, restCount, 1)];
command = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, command);
end

function check_capture(rawRun, count, maximumRestSpanDegrees, selection)
y = unwrap(double(rawRun.y(:, 1)));
baseline = median(y(1:count));
if range(y(1:count)) > deg2rad(maximumRestSpanDegrees)
    error("AeropendulumIdentification:NotAtRest", ...
        "Pre-pulse motion exceeds the rest tolerance. Capture saved; stopping.");
end
if max(abs(y - baseline)) > deg2rad(selection.MaximumExcursionFromHangingDegrees)
    error("AeropendulumIdentification:ExcursionExceeded", ...
        "Measured excursion exceeded the envelope. Capture saved; stopping.");
end
end

function data = build_dataset(runs, cfg)
experiments = cell(size(runs));
for index = 1:numel(runs)
    run = runs{index};
    angle = unwrap(double(run.y(:, 1)));
    baselineCount = find(double(run.u(:)) ~= double(run.u(1)), 1) - 1;
    angle = angle - median(angle(1:baselineCount));
    experiments{index} = iddata(angle, double(run.u(:)) - double(run.u(1)), ...
        1 / double(cfg.mcu.sampleRateHz), ...
        'InputName', {'escPulseWidthAboveMotorOff'}, 'InputUnit', {'us'}, ...
        'OutputName', {'angleFromHanging'}, 'OutputUnit', {'rad'}, ...
        'TimeUnit', 's');
end
data = merge(experiments{:});
end

function coverage = report_coverage(training, validation)
trainingAngles = vertcat(training.OutputData{:});
validationAngles = vertcat(validation.OutputData{:});
coverage = struct("TrainingAngleRangeRadians", ...
    [min(trainingAngles), max(trainingAngles)], ...
    "ValidationAngleRangeRadians", [min(validationAngles), max(validationAngles)]);
fprintf("Measured training angle range: %.2f to %.2f deg from hanging.\n", ...
    rad2deg(coverage.TrainingAngleRangeRadians));
fprintf("Measured validation angle range: %.2f to %.2f deg from hanging.\n", ...
    rad2deg(coverage.ValidationAngleRangeRadians));
end

