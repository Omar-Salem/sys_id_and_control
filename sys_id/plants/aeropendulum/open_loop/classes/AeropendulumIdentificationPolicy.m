classdef AeropendulumIdentificationPolicy < IdentificationPolicy
    properties (Constant)
        LocalAngleHalfSpanDegrees = 5
        MotorOffBaselineSeconds = 2
    end
    properties (SetAccess=private)
        AnglesDegrees
        CommandsUs
        RequestedAnglesDegrees
    end
    methods
        function obj = AeropendulumIdentificationPolicy(equilibriumMap,maximumExcursionDegrees)
        arguments
            equilibriumMap struct
            maximumExcursionDegrees (1,1) double {mustBePositive} = Inf
        end
        assert(equilibriumMap.ReferenceStable,'Identification:UnstableMapReference', ...
            'Equilibrium-map hanging reference is unstable.');
        targets = equilibriumMap.Targets;
        obj.RequestedAnglesDegrees=targets.TargetFromHangingDegrees;
        usable = isfinite(targets.AscendingCommandUs) & ...
            targets.TargetFromHangingDegrees<=maximumExcursionDegrees;
        obj.AnglesDegrees = targets.TargetFromHangingDegrees(usable);
        obj.CommandsUs = targets.AscendingCommandUs(usable);
        assert(numel(obj.AnglesDegrees)>=2 && ...
            all(diff(obj.CommandsUs)>0),'Identification:InsufficientMappedCoverage', ...
            'At least two reachable operating points with increasing commands are required; do not extrapolate unavailable targets.');
        end

        function bounds = operating_envelope_limits(obj, cfg, ~)
        required=obj.RequestedAnglesDegrees(obj.RequestedAnglesDegrees<=cfg.safeStep.maximumExcursionFromHangingDegrees);
        missing=setdiff(required,obj.AnglesDegrees);
        assert(isempty(missing),'Identification:MissingRequestedCoverage', ...
            'Missing ascending equilibrium coverage at %s° (%s rad). Review or confirm those targets before identification; the range will not be silently reduced.', ...
            strjoin(string(missing),', '),strjoin(string(deg2rad(missing)),', '));
        configured = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(obj.CommandsUs(1)>=configured(1) && obj.CommandsUs(end)<=configured(2), ...
            'Identification:MapCommandRange','Mapped targets must span distinct commands within configured ESC limits.');
        bounds = double(signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators,[obj.CommandsUs(1);obj.CommandsUs(end)])).';
        assert(bounds(1)<bounds(2),'Identification:MapCommandRange','Mapped command span collapses after quantization.');
        end

        function bounds = extrapolation_envelope_limits(obj,cfg,dynamics)
        % Independent waveforms within measured coverage, not unmeasured amplitudes.
        bounds = obj.operating_envelope_limits(cfg,dynamics);
        end

        function profile = prepare_profile(obj,profile,cfg,dynamics)
        fs = cfg.mcu.sampleRateHz;
        baselineCount = ceil(obj.MotorOffBaselineSeconds*fs);
        validateattributes(baselineCount,{'numeric'},{'scalar','integer','positive'});
        preparationCount = max(1,ceil(dynamics.SettlingTime*fs));
        bounds = obj.operating_envelope_limits(cfg,dynamics);
        lowerAngle = min(obj.AnglesDegrees);upperAngle = max(obj.AnglesDegrees);
        for dataset = 1:numel(profile.DataSets)
            inputs = profile.DataSets(dataset).InputCommands;
            for run = 1:numel(inputs)
                nominal = double(inputs{run});
                fraction = min(1,max(0,(nominal-bounds(1))/diff(bounds)));
                initialCommand = mean(bounds);
                commandBounds = bounds;
                if dataset==1 && run<numel(inputs) && run<=numel(obj.CommandsUs)
                    initialCommand = obj.CommandsUs(run);
                    % Scale the local command window from the measured envelope.
                    angleSpan=range(obj.AnglesDegrees);
                    if angleSpan>0
                        halfSpan=diff(bounds)*min(1,obj.LocalAngleHalfSpanDegrees/angleSpan);
                        commandBounds=[max(bounds(1),initialCommand-halfSpan), ...
                            min(bounds(2),initialCommand+halfSpan)];
                    end
                end
                excitation = commandBounds(1)+fraction*diff(commandBounds);
                motorOff = signals.ActuatorInput.lower_limit(cfg.actuators);
                inputs{run} = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
                    [repmat(motorOff,baselineCount,1); ...
                    repmat(initialCommand,preparationCount,1);excitation]);
            end
            profile.DataSets(dataset).InputCommands = inputs;
        end
        profile.DataSets(1).PlotTitle = "1. Training: local and broad mapped-angle APRBS";
        profile.DataSets(2).PlotTitle = "2. Validation: repeated mapped-angle chirp";
        profile.DataSets(3).PlotTitle = "3. Independent test: mapped-angle coverage, distinct ramped APRBS";
        profile.MappedAnglesDegrees = obj.AnglesDegrees;
        profile.MappedCommandsUs = obj.CommandsUs;
        profile.MotorOffBaselineSampleCount = baselineCount;
        profile.PoweredPreparationSampleCount = preparationCount;
        fprintf('Mapped identification: %.1f..%.1f° (%.4f..%.4f rad) from hanging; %.0f..%.0f us.\n', ...
            lowerAngle,upperAngle,deg2rad(lowerAngle),deg2rad(upperAngle),bounds);
        fprintf('Training: local APRBS at reachable targets, then broad coverage. Validation/test: independent broad profiles.\n');
        fprintf('Each record retains %.2f s motor-off baseline and %.2f s powered preparation before %.2f s excitation.\n', ...
            baselineCount/fs,preparationCount/fs,profile.PhaseDurationSeconds);
        end
    end
end
