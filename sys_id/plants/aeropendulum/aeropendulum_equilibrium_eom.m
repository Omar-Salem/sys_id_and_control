function [dx, y] = aeropendulum_equilibrium_eom( ...
        ~, x, u, gravityGain, damping, onsetRatio, linearRatio, ...
        quadraticRatio, actuatorTimeConstant, coulomb, quadraticDrag, varargin)
% Angular-equilibrium actuator characteristic learned from pendulum captures.
% States: filtered-measurement angle model, angular rate, angular acceleration.
modelData = varargin{1}{1};
speedScale=modelData.FrictionSpeedScale;
v = (u(1)-modelData.MotorOffCommandUs)/modelData.CommandSpanUs;
effective = max(0,v-modelData.NormalizedDeadband);
powered = double(v>modelData.NormalizedDeadband);
target = gravityGain*modelData.Direction*powered* ...
    (onsetRatio+linearRatio*effective+quadraticRatio*effective^2);
y = x(1);
loadAcceleration = 0;
if numel(u)>1
    loadAcceleration = u(2);
end
dx = [x(2); ...
    -gravityGain*sin(x(1))-damping*x(2)-coulomb*tanh(x(2)/speedScale)- ...
    quadraticDrag*x(2)*abs(x(2))+x(3)+loadAcceleration; ...
    (target-x(3))/actuatorTimeConstant];
end
