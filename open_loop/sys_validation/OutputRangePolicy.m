classdef (Abstract) OutputRangePolicy
    methods (Abstract)
        inputLevels = input_levels(obj, cfg, inputStepFraction)
        responseDirection = expected_response_direction(obj, cfg)
        stopCondition = stop_condition(obj, cfg)
    end

    methods (Static)
        function stopCondition = no_stop_condition()
        stopCondition = struct( ...
            "Enabled", false, ...
            "OutputThreshold", nan, ...
            "Direction", 0, ...
            "Description", "none");
        end

        function stopCondition = output_threshold_stop_condition( ...
                outputThreshold, direction, description)
        stopCondition = struct( ...
            "Enabled", true, ...
            "OutputThreshold", core.RunData.convert_to_numeric_scalar(outputThreshold), ...
            "Direction", core.RunData.convert_to_numeric_scalar(direction), ...
            "Description", string(description));
        end

        function inputLevels = full_actuator_range_input_levels(actuatorCfg, inputStepFraction)
        inputLimits = core.ActuatorInput.configured_input_limits(actuatorCfg);
        inputSpan = core.ActuatorInput.calculate_actuator_input_span(actuatorCfg);
        inputStep = core.RunData.convert_to_numeric_scalar(inputStepFraction) * inputSpan;
        rawInputLevels = inputLimits(1):inputStep:inputLimits(2);
        rawInputLevels = [rawInputLevels inputLimits(2)];
        inputLevels = core.ActuatorInput.cast_actuator_input_values(actuatorCfg, rawInputLevels);
        inputLevels = unique(inputLevels(:), "stable");
        end
    end
end
