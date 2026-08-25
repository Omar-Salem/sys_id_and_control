classdef DcMotorOutputRangePolicy < OutputRangePolicy
    methods
        function inputLevels = input_levels(~, cfg, inputStepFraction)
        inputLevels = OutputRangePolicy.full_actuator_range_input_levels( ...
            cfg.actuator, ...
            inputStepFraction);
        end

        function responseDirection = expected_response_direction(~, ~)
        responseDirection = 1;
        end

        function stopCondition = stop_condition(~, ~)
        stopCondition = OutputRangePolicy.no_stop_condition();
        end
    end
end
