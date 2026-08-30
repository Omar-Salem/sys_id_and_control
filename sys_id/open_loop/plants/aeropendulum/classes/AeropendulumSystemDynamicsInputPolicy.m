classdef AeropendulumSystemDynamicsInputPolicy < SystemDynamicsInputPolicy
    properties (Access = private)
        CommandLimit
    end

    methods
        function obj = AeropendulumSystemDynamicsInputPolicy(commandLimit)
        arguments
            commandLimit
        end

        obj.CommandLimit = commandLimit;
        end

        function baselineCommand = baseline_command(~, cfg)
        baselineCommand = cfg.actuator.lowerLimit;
        end

        function stepCommand = step_command(obj, cfg, ~, baselineCommand)
        stepCommandGenerator = AeropendulumStepCommandGenerator(cfg);
        stepCommand = stepCommandGenerator.run( ...
            baselineCommand, ...
            obj.CommandLimit);
        end
    end
end
