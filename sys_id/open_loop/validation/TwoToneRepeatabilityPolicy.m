classdef TwoToneRepeatabilityPolicy < RepeatabilityPolicy
    properties (Access=private)
        UpperCommand
        ResetCommand
    end
    methods
        function obj = TwoToneRepeatabilityPolicy(upperCommand,resetCommand)
        arguments
            upperCommand = []
            resetCommand (1,1) double {mustBeFinite} = 0
        end
        if ~isempty(upperCommand)
            validateattributes(upperCommand,{'numeric'},{'scalar','finite'});
        end
        obj.UpperCommand=upperCommand;
        obj.ResetCommand=resetCommand;
        end

        function name = profile_name(obj)
        name="FULL-RANGE TWO-TONE";
        if ~isempty(obj.UpperCommand), name="BOUNDED TWO-TONE"; end
        end

        function description = profile_description(~)
        description="Continuous two-tone command across selected bounds; frequencies scale with fitted plant bandwidth.";
        end

        function activeInput = active_input(obj,cfg,tSeconds,systemDynamics,sampleRateHz)
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(isequal(size(limits),[1 2]),'Repeatability:InvalidCommandRange', ...
            'One actuator is required for a two-tone repeatability profile.');
        upper=limits(2);
        if ~isempty(obj.UpperCommand), upper=obj.UpperCommand; end
        assert(upper>limits(1) && upper<=limits(2) && ...
            obj.ResetCommand>=limits(1) && obj.ResetCommand<=limits(2), ...
            'Repeatability:InvalidCommandRange','Excitation bounds and reset must lie within configured actuator limits.');
        activeInput=obj.bounded_two_tone_input( ...
            cfg,tSeconds,systemDynamics,sampleRateHz,limits(1),upper);
        end

        function command = reset_command(obj,~)
        command=obj.ResetCommand;
        end
    end
end
