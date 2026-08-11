classdef AeropendulumStepCommandGenerator
    properties (Constant, Access = private)
        StepFractions = 0.10:0.10:0.90
    end

    properties (Access = private)
        Config
    end

    methods
        function obj = AeropendulumStepCommandGenerator(cfg)
        arguments
            cfg
        end

        obj.Config = cfg;
        end

        function stepCommands = run(obj, baselineCommand, horizonTriggerCommand)
        stepCommands = obj.select_step_commands( ...
            baselineCommand, ...
            horizonTriggerCommand);

        cfg = obj.Config;
        fprintf( ...
            "Aeropendulum safe step candidates: %.0f -> %.0f %s (horizon %.0f %s).\n", ...
            stepCommands(1), ...
            stepCommands(end), ...
            char(string(cfg.actuator.units)), ...
            horizonTriggerCommand, ...
            char(string(cfg.actuator.units)));
        end
    end

    methods (Access = private)
        function stepCommands = select_step_commands(obj, ...
                baselineCommand, horizonTriggerCommand)
        safeSpan = double(horizonTriggerCommand) - double(baselineCommand);
        rawStepCommands = double(baselineCommand) + ...
            AeropendulumStepCommandGenerator.StepFractions * safeSpan;
        stepCommands = unique( ...
            core.ActuatorInput.cast_actuator_input_values( ...
                obj.Config.actuator, ...
                rawStepCommands), ...
            "stable");
        stepCommands = double(stepCommands(:));
        stepCommands = stepCommands( ...
            stepCommands > baselineCommand & stepCommands < horizonTriggerCommand);

        if ~isempty(stepCommands)
            return
        end

        error("Aeropendulum:InvalidSafeStepCommand", ...
            "No safe step command candidate found between baseline %.0f and horizon trigger %.0f.", ...
            baselineCommand, ...
            horizonTriggerCommand);
        end
    end
end
