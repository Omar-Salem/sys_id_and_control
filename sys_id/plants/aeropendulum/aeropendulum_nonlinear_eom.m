function [dx, y] = aeropendulum_nonlinear_eom( ...
        ~, x, u, gravityGain, damping, linearCommandGain, ...
        quadraticCommandGain, actuatorTimeConstant, commandDeadband, varargin)
% Nonlinear grey-box model learned from pendulum input/angle captures.
% States: angle from hanging (rad), angular rate (rad/s), actuator-induced
% angular acceleration (rad/s^2). No measured thrust calibration is used.
% FileArgument supplies only the motor-off command and command normalization.
modelData = varargin{1}{1};
normalizedCommand = (u(1) - modelData.MotorOffCommandUs) / modelData.CommandSpanUs;
effectiveCommand = max(0, normalizedCommand - commandDeadband);
targetAcceleration = linearCommandGain * effectiveCommand + ...
    quadraticCommandGain * effectiveCommand^2;
y = x(1);
dx = [x(2); ...
    -gravityGain * sin(x(1)) - damping * x(2) + x(3); ...
    (targetAcceleration - x(3)) / actuatorTimeConstant];
end
