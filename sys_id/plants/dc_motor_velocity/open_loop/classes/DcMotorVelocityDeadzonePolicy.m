classdef DcMotorVelocityDeadzonePolicy < DcMotorDeadzonePolicy
    methods
        function position = position_control(~)
        position = false;
        end

        function gain = response_gain(~, dynamics)
        gain = dynamics.Gain;
        end

        function output = motion_output(~, raw, ~)
        output = signals.RunData.primary_output(raw);
        end

        function cfg = measurement_config(~, cfg)
        end
    end
end
