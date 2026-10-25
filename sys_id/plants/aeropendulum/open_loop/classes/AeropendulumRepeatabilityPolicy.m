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
        name = "ENERGY-BOUNDED STEP";
        end

        function description = profile_description(~)
        description = "Repeat the selected bounded step from hanging rest, with motor-off resets.";
        end

        function activeInput = active_input(obj, cfg, tSeconds, ~, ~)
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        if size(limits, 1) ~= 1 || obj.StepCommandUs <= limits(1, 1) || ...
                obj.StepCommandUs > limits(1, 2)
            error('Repeatability:InvalidCommandRange', ...
                'The bounded step must be above motor-off within one actuator''s configured limits.');
        end
        activeInput = repmat(obj.StepCommandUs, size(tSeconds));
        end

        function resetCommand = reset_command(~, cfg)
        resetCommand = signals.ActuatorInput.lower_limit(cfg.actuators);
        end

        function validate_reset(obj, cfg, rawRun, hangingPitchRadians)
        % Check after capture so an unsettled return stops further pulses.
        powered = find(double(rawRun.u(:)) > double(obj.reset_command(cfg)));
        resetCount = numel(rawRun.u) - powered(end);
        windowCount = max(1, floor(.4 * resetCount));
        pitch = double(rawRun.y(end-windowCount+1:end, 1));
        tolerance = deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees);
        if any(~isfinite(pitch)) || range(pitch) > tolerance || ...
                abs(median(pitch) - hangingPitchRadians) > tolerance
            error('AeropendulumRepeatability:NotAtRest', ...
                'The motor-off tail has not settled at hanging rest; stopping further repeatability pulses.');
        end
        end
    end
end
