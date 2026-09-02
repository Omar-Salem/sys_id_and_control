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
        baselineCommand = core.SignalConfig.primary_input_lower_limit(cfg);
        end

        function stepCommand = step_command(obj, ~, ~, ~)
        error("Aeropendulum:UseGuidedSystemDynamicsPipeline", ...
            "Aeropendulum system dynamics must use run_aeropendulum_open_loop so commands are planned from the static thrust map and rig physics. Ignoring legacy command limit %.0f.", ...
            obj.CommandLimit);
        end
    end
end
