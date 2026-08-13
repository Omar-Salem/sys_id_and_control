classdef AeropendulumSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    properties (Access = private)
        HorizonTriggerCommand
    end

    methods
        function obj = AeropendulumSystemDynamicsInputPolicy(horizonTriggerCommand)
        arguments
            horizonTriggerCommand
        end

        obj.HorizonTriggerCommand = core.RunData.convert_to_numeric_scalar( ...
            horizonTriggerCommand);
        end

        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = cfg.actuator.lowerLimit;
        end

        function stepCommand = step_command(obj, cfg, ~, baselineCommand)
        stepCommandGenerator = AeropendulumStepCommandGenerator(cfg);
        stepCommand = stepCommandGenerator.run( ...
            baselineCommand, ...
            obj.HorizonTriggerCommand);
        end
    end
end
