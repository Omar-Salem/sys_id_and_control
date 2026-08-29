classdef AeropendulumOutputRangePolicy < OutputRangePolicy
    methods
        function inputLevels = input_levels(~, cfg, inputStepFraction)
        inputLevels = OutputRangePolicy.full_actuator_range_input_levels( ...
            cfg.actuator, ...
            inputStepFraction);
        end

        function stopCondition = stop_condition(~, ~)
        stopCondition = OutputRangePolicy.output_floor_stop_condition( ...
            0.174533, ...
            "stop when pitch angle reaches 0.174533 rad");
        end
    end
end
