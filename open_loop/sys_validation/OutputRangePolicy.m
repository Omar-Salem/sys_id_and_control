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
            "OutputThreshold", double(outputThreshold), ...
            "Direction", double(direction), ...
            "Description", string(description));
        end

        function inputLevels = full_actuator_range_input_levels(actuatorCfg, inputStepFraction)
        inputSpan = double(core.ActuatorInput.calculate_actuator_input_span(actuatorCfg));
        inputStep = double(inputStepFraction) * inputSpan;
        rawInputLevels = double(actuatorCfg.lowerLimit):inputStep:double(actuatorCfg.upperLimit);
        rawInputLevels = [rawInputLevels double(actuatorCfg.upperLimit)];
        inputLevels = core.ActuatorInput.cast_actuator_input_values(actuatorCfg, rawInputLevels);
        inputLevels = unique(inputLevels(:), "stable");
        end
    end
end
