function [dx, y] = aeropendulum_thrust_map_eom( ...
        ~, x, u, gravityGain, damping, thrustGain, actuatorTimeConstant, varargin)
% States: angle, angular rate, actuator-induced angular acceleration.
mapData = varargin{1}{1};
targetAcceleration = thrustGain * AeropendulumThrustMapModel.evaluate(mapData,u(1));
y = x(1);
dx = [x(2); ...
    -gravityGain*sin(x(1))-damping*x(2)+x(3); ...
    (targetAcceleration-x(3))/actuatorTimeConstant];
end
