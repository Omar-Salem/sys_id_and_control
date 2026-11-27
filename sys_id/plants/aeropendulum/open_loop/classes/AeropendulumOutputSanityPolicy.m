classdef AeropendulumOutputSanityPolicy
    properties (Constant)
        BaselineDurationSeconds = SystemDynamicsPlanner.DefaultPreStepDurationSeconds
        PlateauDurationSeconds = 0.4
        MeasurementWindowSeconds = 0.2
        MotorOffTailSeconds = SystemDynamicsPlanner.DefaultPreStepDurationSeconds
    end
    properties (Access=private)
        Config
        Protocol
        AcquireRun
    end
    methods
        function obj=AeropendulumOutputSanityPolicy(cfg,protocol,acquireRun)
        obj.Config=cfg;
        obj.Protocol=protocol;
        obj.AcquireRun=acquireRun;
        end
        function limits = baseline_limits(~,cfg,samples)
        measured=AeropendulumEquilibriumMap.baseline_limits(cfg,samples);
        limits=struct('NoiseSigma',measured.NoiseSigmaRadians, ...
            'MovementThreshold',measured.MovementThresholdRadians);
        end
        function result = run(obj)
            result = obj.capture(signals.ActuatorInput.lower_limit(obj.Config.actuators));
            result.Checks = struct( ...
                'ResponseObserved', max(result.Excursions) >= result.MovementThreshold, ...
                'CorrectDirection', min(result.Excursions) >= -result.MovementThreshold);
            result.Passed = all(structfun(@(passed) passed, result.Checks));
            result.RawRuns = {result.RawRun};
            if ~result.Passed
                disp(result.Checks);
                error('OutputSanity:ChecksFailed', ...
                    'Output sanity failed. Check the baseline-relative response and direction.');
            end
        end
        function result = capture(obj, startCommandUs)
            arguments
                obj
                startCommandUs (1, 1) double
            end
            cfg = obj.Config;
            fs = cfg.mcu.sampleRateHz;
            limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
            stepCommandUs=limits(2);
            assert(isequal(size(limits),[1 2]) && isscalar(stepCommandUs) && ...
                isfinite(stepCommandUs) && stepCommandUs>limits(1) && stepCommandUs<=limits(2), ...
                'OutputSanity:InvalidStepCommand','Staircase ceiling must be within configured actuator limits.');
            baseline = double(signals.ActuatorInput.lower_limit(cfg.actuators));
            increment = .01 * (cfg.actuators.fullScaleUpperLimit - cfg.actuators.fullScaleLowerLimit);
            first = min(stepCommandUs, max(baseline + increment, startCommandUs));
            commands = unique([first:increment:stepCommandUs, stepCommandUs]).';
            commands = double(signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, commands));
            baselineCount = max(2, round(obj.BaselineDurationSeconds * fs));
            plateauCount = max(2, round(obj.PlateauDurationSeconds * fs));
            windowCount = max(1, round(obj.MeasurementWindowSeconds * fs));
            validateattributes(plateauCount, {'numeric'}, {'>=', 2 * windowCount});
            tailCount = max(1, round(obj.MotorOffTailSeconds * fs));
            [input,~,~,~]=signals.StaircaseInput.build( ...
                cfg.actuators,[baseline;commands;baseline], ...
                [baselineCount;repmat(plateauCount,numel(commands),1);tailCount]);
            fprintf('Staircase: %.0f to %.0f us; %.2f s per level; %.2f s total.\n', ...
                commands(1), commands(end), plateauCount/fs, numel(input)/fs);
            rawRun = obj.AcquireRun(cfg, obj.Protocol, input, "mapped output sanity staircase");
            acquisition.RunValidator.validate_output_sanity(rawRun, ...
                "mapped output sanity staircase", cfg,config.SignalConfig.operational_output_indices(cfg));

            input=input(1:numel(rawRun.t),:);
            [observed,observedStarts,observedEnds]=signals.StaircaseInput.observed(rawRun.u(:,1),2*windowCount);
            powered=observed~=baseline;
            commands=observed(powered);
            starts=observedStarts(powered);ends=observedEnds(powered);
            output = double(signals.RunData.primary_output(rawRun));
            rest = output(1:baselineCount);
            baselineOutput = median(rest);
            limits=obj.baseline_limits(cfg,rest);
            noiseSigma=limits.NoiseSigma;
            threshold=limits.MovementThreshold;
            windows = zeros(numel(commands), 2);
            for index = 1:numel(commands)
                last = ends(index);
                stats=PlateauAnalysis.summarize(reshape(output(last-2*windowCount+1:last),windowCount,2));
                windows(index,:)=stats.Median-baselineOutput;
            end
            outputDirection=AeropendulumOutputSanityPolicy.discover_direction(windows(:,2),threshold);
            windows=outputDirection*windows;
            result = struct('Commands', commands, 'Excursions', windows(:, 2), ...
                'OutputDirection',outputDirection, ...
                'WindowExcursions', windows, 'BaselineOutput', baselineOutput, ...
                'BaselineNoiseSigma', noiseSigma, 'MovementThreshold', threshold, ...
                'PlateauStarts', starts, 'PlateauEnds', ends, 'StepCommand', stepCommandUs, ...
                'InputVector', input, 'RawRun', rawRun);
        end
    end
    methods (Static)
        function direction=discover_direction(displacement,threshold)
        validateattributes(displacement,{'numeric'},{'vector','finite'});
        validateattributes(threshold,{'numeric'},{'scalar','positive','finite'});
        first=find(abs(displacement)>threshold,1);
        direction=0;
        if ~isempty(first), direction=sign(displacement(first)); end
        end
    end

end
