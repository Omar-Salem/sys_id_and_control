classdef AeropendulumSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = cfg.actuator.lowerLimit;
        end

        function stepCommand = step_command(~, cfg, protocol, baselineCommand)
        calibrator = AeropendulumHorizonCalibrator(cfg, protocol);
        stepCommand = calibrator.run(baselineCommand);
        end
    end
end
