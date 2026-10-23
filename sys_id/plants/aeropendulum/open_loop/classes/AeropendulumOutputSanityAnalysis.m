classdef AeropendulumOutputSanityAnalysis
    properties (Access = private)
        Config
        Protocol
        ThrustMap
        AcquireRun
    end

    methods
        function obj = AeropendulumOutputSanityAnalysis(cfg, protocol, thrustMap, acquireRun)
        arguments
            cfg struct
            protocol struct
            thrustMap struct
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.ThrustMap = thrustMap;
        obj.AcquireRun = acquireRun;
        end

        function result = run(obj)
        % Increase ESC command by one full-scale percent until angle targets are reached.
        cfg = obj.Config;
        protocol = obj.Protocol;
        thrustMap = obj.ThrustMap;
        acquireRun = obj.AcquireRun;

        targets = deg2rad(45);
        actuator = cfg.actuators;
        baselineCommand = signals.ActuatorInput.lower_limit(actuator);
        % Derive the ceiling before any acquisition; a low PWM value is not evidence of safety.
        stepSelection = AeropendulumStepSafety.select_step(cfg, thrustMap);
        maximumCommand = min(signals.ActuatorInput.upper_limit(actuator), stepSelection.CommandUs);
        commandIncrement = 0.01 * (actuator.fullScaleUpperLimit - actuator.fullScaleLowerLimit);
        if baselineCommand + commandIncrement > maximumCommand
            error('AeropendulumSanity:NoSafeIncrement', ...
                'The first 1%% increment exceeds the physics/thrust-map ceiling of %.0f us.', maximumCommand);
        end
        fprintf('Sanity physics/thrust-map ceiling: %.0f us.\n', maximumCommand);
        sampleRateHz = cfg.mcu.sampleRateHz;
        preStepCount = round(SystemDynamicsPlanner.DefaultPreStepDurationSeconds * sampleRateHz);
        holdCount = round(SystemDynamicsPlanner.DefaultStepDurationSeconds * sampleRateHz);
        steadyCount = max(1, round(0.30 * holdCount));

        baselineRun = capture(repmat(baselineCommand, preStepCount + holdCount, 1), ...
            "aeropendulum sanity baseline");
        baselineSamples = double(baselineRun.y(end-steadyCount+1:end, 1));
        baselineAngle = median(baselineSamples);
        fprintf('Hanging baseline pitch: %.5f rad.\n', baselineAngle);
        rawRuns = {baselineRun};
        commands = zeros(0, 1);
        excursions = zeros(0, 1);
        targetCommands = nan(size(targets));
        targetExcursions = nan(size(targets));
        nextTarget = 1;
        command = baselineCommand + commandIncrement;
        while command <= maximumCommand
            restRun = capture(repmat(baselineCommand, preStepCount + holdCount, 1), ...
                "aeropendulum sanity rest check");
            rawRuns{end + 1, 1} = restRun;
            restAngles = double(restRun.y(:, 1));
            rest = AeropendulumResponseAssessment.rest(restAngles(1:steadyCount), ...
                restAngles(end-steadyCount+1:end), sampleRateHz, ...
                cfg.validation.movementDiscovery.maximumRestSpanDegrees);
            offset = abs(median(restAngles(end-steadyCount+1:end)) - baselineAngle);
            if ~rest.IsAtRest || offset > rest.ThresholdRadians
                error('AeropendulumSanity:NotAtHangingRest', ...
                    'The energy bound requires hanging rest; no powered trial was sent.');
            end
            appliedInput = [repmat(baselineCommand, preStepCount, 1); ...
                repmat(command, holdCount, 1)];
            runName = string(sprintf('aeropendulum sanity step %.0f us', command));
            rawRun = capture(appliedInput, runName);
            rawRuns{end + 1, 1} = rawRun;
            steadyAngle = median(double(rawRun.y(end-steadyCount+1:end, 1)));
            excursion = baselineAngle - steadyAngle;
            commands(end + 1, 1) = command;
            excursions(end + 1, 1) = excursion;
            fprintf('Sanity command %.0f us: pitch %.5f rad; baseline %.5f rad; excursion %.5f rad.\n', ...
                command, steadyAngle, baselineAngle, excursion);

            while nextTarget <= numel(targets) && excursion >= targets(nextTarget)
                targetCommands(nextTarget) = command;
                targetExcursions(nextTarget) = excursion;
                fprintf('Reached target %.5f rad at %.0f us.\n', targets(nextTarget), command);
                nextTarget = nextTarget + 1;
            end
            if nextTarget > numel(targets)
                break
            end
            command = command + commandIncrement;
        end

        if nextTarget <= numel(targets)
            error('AeropendulumSanity:TargetNotReached', ...
                'Target %.5f rad was not reached within the physics/thrust-map command ceiling of %.0f us.', ...
                targets(nextTarget), maximumCommand);
        end
        result = struct('Passed', true, 'BaselineAngleRadians', baselineAngle, ...
            'CommandIncrementUs', commandIncrement, 'CommandsUs', commands, ...
            'ExcursionsRadians', excursions, 'TargetAnglesRadians', targets, ...
            'TargetCommandsUs', targetCommands, 'TargetExcursionsRadians', targetExcursions, ...
            'RawRuns', {rawRuns}, 'StepSelection', stepSelection);

            function rawRun = capture(input, runName)
                input = signals.ActuatorInput.cast_actuator_input_values(actuator, input);
                rawRun = acquireRun(cfg, protocol, input, runName);
                acquisition.RunValidator.validate_acquisition( ...
                    rawRun, input, protocol, sampleRateHz, runName);
                acquisition.RunValidator.validate_output_sanity( ...
                    rawRun, runName, cfg.validation.outputSanity);
            end
        end
    end
end
