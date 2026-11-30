classdef AeropendulumIdentificationPolicy < IdentificationPolicy
    properties (Constant)
        MotorOffBaselineSeconds = 2
    end
    properties (SetAccess=private)
        AnglesDegrees
        CommandsUs
        RequestedAnglesDegrees
    end
    methods
        function command = reset_command(~,cfg)
        command = signals.ActuatorInput.lower_limit(cfg.actuators);
        end

        function [input,baselineCount,preparationCount] = preparation_input(obj,cfg,timing)
        fs = cfg.mcu.sampleRateHz;
        baselineCount = ceil(obj.MotorOffBaselineSeconds*fs);
        preparationCount = max(1,ceil(timing.RecoverySeconds*fs));
        bounds = obj.operating_envelope_limits(cfg,timing);
        input = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
            [repmat(obj.reset_command(cfg),baselineCount,1); ...
             repmat(mean(bounds),preparationCount,1)]);
        end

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

        function profile = plan(obj, cfg, protocol, dynamics)
        design = struct('FrequencyReferenceHz', max(dynamics.BandwidthHz), ...
            'TransitionTimeSeconds', max(dynamics.Tau), ...
            'DurationSeconds', signals.IdentificationInput.identification_phase_duration_seconds(max(dynamics.BandwidthHz)), ...
            'MaximumDelaySeconds', dynamics.SettlingTime);
        profile = IdentificationDataAcquirer.build_identification_profile(cfg, protocol, design, ...
            obj.operating_envelope_limits(cfg, dynamics), obj.extrapolation_envelope_limits(cfg, dynamics));
        profile = obj.prepare_profile(profile, cfg, dynamics);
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
        assert(bounds(1)>configured(1) && bounds(1)<bounds(2), ...
            'Identification:MapCommandRange','Mapped powered commands must span distinct levels above motor-off after quantization.');
        end

        function bounds = extrapolation_envelope_limits(obj,cfg,dynamics)
        % Independent waveforms within measured coverage, not unmeasured amplitudes.
        bounds = obj.operating_envelope_limits(cfg,dynamics);
        end

        function profile = prepare_profile(obj,profile,cfg,dynamics)
        fs = cfg.mcu.sampleRateHz;
        [preparation,baselineCount,preparationCount] = obj.preparation_input( ...
            cfg,RepeatabilityAnalysis.settling_timing(dynamics));
        bounds = obj.operating_envelope_limits(cfg,dynamics);
        training=profile.DataSets(1).InputCommands;
        runCount=numel(training);
        lowerAngle = min(obj.AnglesDegrees);upperAngle = max(obj.AnglesDegrees);
        for dataset = 1:numel(profile.DataSets)
            inputs = profile.DataSets(dataset).InputCommands;
            for run = 1:numel(inputs)
                excitation = inputs{run};
                inputs{run} = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
                    [preparation;excitation]);
            end
            profile.DataSets(dataset).InputCommands = inputs;
        end
        profile.DataSets(1).PlotTitle = "1. Training: broad command APRBS";
        profile.DataSets(2).PlotTitle = "2. Validation: repeated command chirp";
        profile.DataSets(3).PlotTitle = "3. Independent test: measured command coverage, distinct ramped APRBS";
        profile.ExcitationStartSample=baselineCount+preparationCount+1;
        profile.MappedAnglesDegrees = obj.AnglesDegrees;
        profile.MappedCommandsUs = obj.CommandsUs;
        profile.MotorOffBaselineSampleCount = baselineCount;
        profile.PoweredPreparationSampleCount = preparationCount;
        fprintf('Mapped identification: %.1f..%.1f° (%.4f..%.4f rad) from hanging; %.0f..%.0f us.\n', ...
            lowerAngle,upperAngle,deg2rad(lowerAngle),deg2rad(upperAngle),bounds);
        fprintf('Training: %d broad APRBS runs across measured command bounds. Validation/test unchanged.\n', ...
            runCount);
        fprintf('Each record retains %.2f s motor-off baseline and %.2f s powered preparation before %.2f s excitation.\n', ...
            baselineCount/fs,preparationCount/fs,profile.PhaseDurationSeconds);
        end
    end
end
