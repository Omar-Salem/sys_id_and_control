classdef AeropendulumIdentificationAcquirer
    properties (Access = private)
        Config
        Protocol
        Selection
    end
    methods
        function obj = AeropendulumIdentificationAcquirer(cfg, protocol, selection)
            obj.Config = cfg;
            obj.Protocol = protocol;
            obj.Selection = selection;
        end
        function identification = run(obj, outputPath)
            cfg = obj.Config;
            protocol = obj.Protocol;
            selection = obj.Selection;
            settings = cfg.nonlinearIdentification;
            inputLimits = double(signals.ActuatorInput.configured_input_limits(cfg.actuators));
            commandLimits = [selection.BaselineCommandUs, ...
                min(selection.CommandUs, max(inputLimits))];
            validateattributes(settings.commandFractions, {'numeric'}, ...
                {'vector', 'finite', 'positive', '<=', 1});
            validateattributes(settings.maximumRestSpanDegrees, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            commands = unique(round(commandLimits(1) + ...
                settings.commandFractions(:) * diff(commandLimits)));
            if numel(commands) < 3 || any(commands <= commandLimits(1)) || ...
                    any(commands > commandLimits(2))
                error("AeropendulumIdentification:InvalidCommands", ...
                    "At least three distinct nonzero pulse levels within the safe bound are required.");
            end
            validateattributes(settings.trainingPulseSeconds, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            validateattributes(settings.validationPulseSeconds, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            validateattributes(settings.testPulseSeconds, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            validateattributes(settings.restSeconds, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            captures = cell(numel(commands), 3);
            save(outputPath, "cfg", "settings", "selection", "commands", ...
                "captures", "-append");
            fprintf("Independent pulses: %.0f to %.0f us; excursion limit %.1f deg.\n", ...
                commands(1), commands(end), selection.MaximumExcursionFromHangingDegrees);
            fprintf("Captures are checked AFTER acquisition; this is not a live angle interlock.\n");
            for levelIndex = 1:numel(commands)
                for splitIndex = 1:3
                    pulseDurations = [settings.trainingPulseSeconds, ...
                        settings.validationPulseSeconds, settings.testPulseSeconds];
                    runName = sprintf("aeropendulum level %d split %d", levelIndex, splitIndex);
                    input("Let the arm hang freely and settle fully at motor-off. Clear " + ...
                        "the propeller path. Press Enter for " + string(runName) + ": ", "s");
                    command = build_pulse(cfg, commandLimits(1), commands(levelIndex), ...
                        pulseDurations(splitIndex), settings.restSeconds);
                    rawRun = acquisition.RunAcquisition.acquire_raw_run( ...
                        cfg, protocol, command, runName);
                    captures{levelIndex, splitIndex} = rawRun;
                    save(outputPath, "captures", "-append");
                    acquisition.RunValidator.validate_output_sanity( ...
                        rawRun, runName, cfg.validation.outputSanity);
                    check_capture(rawRun, cfg, settings, selection);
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
                'Commands', commands, 'RawRuns', {captures});
        end
    end
end

function command = build_pulse(cfg, baseline, level, duration, rest)
fs = double(cfg.mcu.sampleRateHz);
command = [repmat(baseline, round(rest * fs), 1); ...
    repmat(level, round(duration * fs), 1); ...
    repmat(baseline, round(rest * fs), 1)];
command = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, command);
end

function check_capture(rawRun, cfg, settings, selection)
y = unwrap(double(rawRun.y(:, 1)));
count = round(settings.restSeconds * double(cfg.mcu.sampleRateHz));
baseline = median(y(1:count));
if range(y(1:count)) > deg2rad(settings.maximumRestSpanDegrees)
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

