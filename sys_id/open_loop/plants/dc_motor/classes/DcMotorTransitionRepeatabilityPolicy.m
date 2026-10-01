classdef DcMotorTransitionRepeatabilityPolicy < RepeatabilityPolicy
    properties (Constant, Access = private)
        lowCommandFraction = 0.15
        mediumCommandFraction = 0.30
    end

    methods
        function name = profile_name(~)
        name = "LOW-SPEED TRANSITION";
        end

        function description = profile_description(~)
        description = ...
            "Forward and reverse start/stop/reversal sequence using zero, 15%, and 30% actuator commands.";
        end

        function activeInput = active_input(~, cfg, tSeconds, ~, ~)
        inputLimits = signals.ActuatorInput.configured_input_limits(cfg.actuators);

        if inputLimits(1) >= 0 || inputLimits(2) <= 0
            error("Repeatability:BidirectionalInputRequired", ...
                "The DC motor transition repeatability profile requires positive and negative actuator limits.");
        end

        lowForwardCommand = ...
            DcMotorTransitionRepeatabilityPolicy.lowCommandFraction * inputLimits(2);
        mediumForwardCommand = ...
            DcMotorTransitionRepeatabilityPolicy.mediumCommandFraction * inputLimits(2);
        lowReverseCommand = ...
            DcMotorTransitionRepeatabilityPolicy.lowCommandFraction * inputLimits(1);
        mediumReverseCommand = ...
            DcMotorTransitionRepeatabilityPolicy.mediumCommandFraction * inputLimits(1);
        commandLevels = [
            0
            lowForwardCommand
            mediumForwardCommand
            0
            lowReverseCommand
            mediumReverseCommand
            lowForwardCommand
            lowReverseCommand
            0
            lowForwardCommand
            0];

        activeInput = DcMotorTransitionRepeatabilityPolicy.build_profile( ...
            numel(tSeconds), ...
            commandLevels);
        end

        function resetCommand = reset_command(~, ~)
        resetCommand = 0;
        end
    end

    methods (Static, Access = private)
        function activeInput = build_profile(sampleCount, commandLevels)
        if sampleCount < numel(commandLevels)
            error("Repeatability:TransitionProfileTooShort", ...
                "The active repeatability profile needs at least one sample per command segment.");
        end

        segmentBoundaries = round(linspace(0, sampleCount, numel(commandLevels) + 1));
        activeInput = zeros(sampleCount, 1);

        for segmentIndex = 1:numel(commandLevels)
            segmentStart = segmentBoundaries(segmentIndex) + 1;
            segmentEnd = segmentBoundaries(segmentIndex + 1);
            activeInput(segmentStart:segmentEnd) = commandLevels(segmentIndex);
        end
        end
    end
end
