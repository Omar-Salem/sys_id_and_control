classdef AeropendulumSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = cfg.actuator.lowerLimit;
        end

        function [stepCommand, stepMetadata] = step_command(~, ...
                cfg, protocol, baselineCommand, inputContext)
        calibrator = AeropendulumHorizonCalibrator(cfg, protocol);
        stepMetadata = calibrator.run( ...
            baselineCommand, ...
            inputContext.StepDurationSeconds);
        stepCommand = stepMetadata.StepCommand;
        end
    end
end
