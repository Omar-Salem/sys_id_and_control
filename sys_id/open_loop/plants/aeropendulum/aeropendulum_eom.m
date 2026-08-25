function [dx, y] = aeropendulum_eom( ...
        ~, x, u, gravityGain, damping, thrustGain, inputTrim, varargin)
y = x(1);
pitchRate = x(2);
commandDelta = u(1) - inputTrim;
pitchAcceleration = ...
    -gravityGain * sin(y) - damping * pitchRate - thrustGain * commandDelta;
dx = [pitchRate; pitchAcceleration];
end
