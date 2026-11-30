classdef AeropendulumRepeatabilityPolicy < RepeatabilityPolicy
    properties (Access=private)
        LowerCommand
        UpperCommand
        MotorOffCommand
    end
    methods
        function output = prepare_output(~, output)
        end

        function obj=AeropendulumRepeatabilityPolicy(lower,upper,motorOff)
        validateattributes([lower upper motorOff],{'numeric'},{'vector','finite','numel',3});
        assert(motorOff<lower && lower<upper,'Aeropendulum:InvalidPoweredRange', ...
            'Powered excitation must have a positive span above motor-off.');
        obj.LowerCommand=lower;
        obj.UpperCommand=upper;
        obj.MotorOffCommand=motorOff;
        end

        function name=profile_name(~)
        name="BOUNDED TWO-TONE";
        end

        function description=profile_description(~)
        description="Powered two-tone command within calibrated thrust coverage, with motor-off resets.";
        end

        function input=active_input(obj,cfg,time,timing,sampleRateHz)
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(obj.MotorOffCommand>=limits(1) && obj.UpperCommand<=limits(2), ...
            'Aeropendulum:InvalidPoweredRange','Excitation and motor-off must lie within actuator limits.');
        input=obj.bounded_two_tone_input(cfg,time,timing,sampleRateHz,obj.LowerCommand,obj.UpperCommand);
        end

        function command=reset_command(obj,~)
        command=obj.MotorOffCommand;
        end
    end
end
