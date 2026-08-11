classdef AeropendulumSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    methods
        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = cfg.actuator.lowerLimit;
        end

        function stepCommand = step_command(~, cfg, protocol, baselineCommand)
        calibrator = AeropendulumHorizonCalibrator(cfg, protocol);
        horizonTriggerCommand = calibrator.run(baselineCommand);
        stepCommandGenerator = AeropendulumStepCommandGenerator(cfg);
        stepCommand = stepCommandGenerator.run( ...
            baselineCommand, ...
            horizonTriggerCommand);
        end
    end
end
