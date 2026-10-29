classdef AeropendulumOutputSanityPolicy
    properties (Constant)
        BaselineDurationSeconds = SystemDynamicsPlanner.DefaultPreStepDurationSeconds
        PlateauDurationSeconds = 0.4
        MeasurementWindowSeconds = 0.2
        MotorOffTailSeconds = SystemDynamicsPlanner.DefaultPreStepDurationSeconds
        OutputDirection = -1
    end
    properties (SetAccess=private)
        StepCommand
    end
    methods
        function obj = AeropendulumOutputSanityPolicy(stepCommandUs)
        obj.StepCommand=stepCommandUs;
        end
        function limits = baseline_limits(~,cfg,samples)
        measured=AeropendulumEquilibriumMap.baseline_limits(cfg,samples);
        limits=struct('NoiseSigma',measured.NoiseSigmaRadians, ...
            'MovementThreshold',measured.MovementThresholdRadians);
        end
    end
end
