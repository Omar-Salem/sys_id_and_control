classdef SelfBalancingMotorTorqueAdapter < OpenLoopRunAcquirer
    properties (Access = private)
        Target
    end

    methods
        function obj = SelfBalancingMotorTorqueAdapter(motorName)
        arguments
            motorName (1, 1) string = "motorB"
        end

        obj.Target = SelfBalancingMotorTorqueAdapter.target_from_name(motorName);
        end

        function appliedInput = build_applied_input(obj, cfg, ~, scalarInput)
        scalarInput = core.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuator, ...
            scalarInput(:));
        appliedInput = zeros(numel(scalarInput), 2);
        appliedInput(:, obj.Target.CommandColumn) = scalarInput;
        appliedInput = core.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuator, ...
            appliedInput);
        end

        function rawRun = project_raw_run(obj, rawRun)
        rawRun.selectedMotor = obj.Target.Name;
        rawRun.u = rawRun.u(:, obj.Target.CommandColumn);
        rawRun.y = rawRun.y(:, obj.Target.OutputColumn);
        end
    end

    methods (Static)
        function target = target_from_name(motorName)
        motorName = lower(strtrim(string(motorName)));

        switch motorName
            case "motora"
                target = SelfBalancingMotorTorqueAdapter.make_target( ...
                    "motorA", ...
                    1, ...
                    1);
            case "motorb"
                target = SelfBalancingMotorTorqueAdapter.make_target( ...
                    "motorB", ...
                    2, ...
                    2);
            otherwise
                error("SelfBalancingMotorTorque:UnsupportedMotor", ...
                    "Torque characterization motor must be motorA or motorB.");
        end
        end
    end

    methods (Static, Access = private)
        function target = make_target(name, commandColumn, outputColumn)
        target = struct( ...
            "Name", string(name), ...
            "CommandColumn", commandColumn, ...
            "OutputColumn", outputColumn);
        end
    end
end
