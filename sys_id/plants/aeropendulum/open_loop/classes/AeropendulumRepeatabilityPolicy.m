classdef AeropendulumRepeatabilityPolicy < RepeatabilityPolicy
    properties (Access = private)
        StepCommandUs
    end

    methods
        function obj = AeropendulumRepeatabilityPolicy(stepCommandUs)
        validateattributes(stepCommandUs, {'numeric'}, {'scalar', 'finite', 'positive'});
        obj.StepCommandUs = double(stepCommandUs);
        end

        function name = profile_name(~)
        name = "BOUNDED TWO-TONE";
        end

        function description = profile_description(~)
        description = "Continuous two-tone command up to the selected step ceiling; frequencies scale with fitted plant bandwidth.";
        end

        function activeInput = active_input(obj, cfg, tSeconds, systemDynamics, sampleRateHz)
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        if size(limits, 1) ~= 1 || obj.StepCommandUs <= limits(1, 1) || ...
                obj.StepCommandUs > limits(1, 2)
            error('Repeatability:InvalidCommandRange', ...
                'The bounded step must be above motor-off within one actuator''s configured limits.');
        end
        activeInput = obj.bounded_two_tone_input( ...
            cfg, tSeconds, systemDynamics, sampleRateHz, limits(1, 1), obj.StepCommandUs);
        end

        function resetCommand = reset_command(~, cfg)
        resetCommand = signals.ActuatorInput.lower_limit(cfg.actuators);
        end
    end
end
