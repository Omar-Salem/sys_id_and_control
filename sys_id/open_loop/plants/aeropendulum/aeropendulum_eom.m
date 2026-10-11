% AEROPENDULUM_EOM Evaluate the continuous-time aeropendulum model for idnlgrey.
% idnlgrey model-file parameter arguments after t, x, and u, in order:
%   t                           Scalar time in seconds (unused).
%   x                           3-by-1 state [angleRad; angularRateRadPerSecond;
%                               motorThrustNewton].
%   u                           ESC command in us; scalar or vector, first value used.
%   dampingTorqueCoefficient    p1; estimated scalar in N*m*s/rad.
%   thrustTimeConstantSeconds   p2; estimated positive scalar in seconds.
%   massKg                      p3; fixed scalar moving-rig mass in kg.
%   centerOfMassArmMeters       p4; fixed pivot-to-COM distance in m.
%   momentInertiaKgMetersSquared p5; fixed inertia about pivot in kg*m^2.
%   motorMomentArmMeters        p6; fixed pivot-to-thrust distance in m.
%   thrustMapBreaks             p7; fixed 1-by-N vector of ESC-command breaks in us.
%   thrustMapCoefficients       p8; fixed (N-1)-by-4 cubic pp coefficients.
%   trimThrustNewton            p9; fixed thrust at inputTrimUs in N.
%   gravityDirectionSign        p10; fixed +1 or -1 gravity torque direction.
%   thrustDirectionSign         p11; fixed +1 or -1 thrust torque direction.
%   gravityMetersPerSecondSquared
%                               p12; fixed environmental gravity in m/s^2.
% Preconditions: validate the input command range and fixed arguments before
% estimation. Set p3-p12 Fixed=true. Constrain p1 >= 0 and p2 > 0.
% Outputs:
%   dx                          3-by-1 state derivative [angleRate;
%                               angularAcceleration; motorThrustRate].
%   y                           Scalar measured angle in radians.
% Torque balance:
%   J*angleAcceleration = gravitySign*m*g*lCOM*cos(angle) - damping*angleRate
%                          + thrustSign*motorArm*(motorThrust-thrust(trim)).
%   motorThrustRate = (thrust(command)-motorThrust)/thrustTimeConstant.
function [dx, y] = aeropendulum_eom( ...
        ~, x, u, dampingTorqueCoefficient, thrustTimeConstantSeconds, ...
        massKg, centerOfMassArmMeters, momentInertiaKgMetersSquared, ...
        motorMomentArmMeters, thrustMapBreaks, thrustMapCoefficients, ...
        trimThrustNewton, ...
        gravityDirectionSign, thrustDirectionSign, ...
        gravityMetersPerSecondSquared)
y = x(1);
pitchRate = x(2);
motorThrustNewton = x(3);
commandUs = u(1);
segmentIndex = find(commandUs < thrustMapBreaks(2:end), 1, "first");
if isempty(segmentIndex)
    segmentIndex = numel(thrustMapBreaks) - 1;
end
localCommandUs = commandUs - thrustMapBreaks(segmentIndex);
segmentCoefficients = thrustMapCoefficients(segmentIndex, :);
commandThrustNewton = ((segmentCoefficients(1) * localCommandUs + ...
    segmentCoefficients(2)) * localCommandUs + ...
    segmentCoefficients(3)) * localCommandUs + segmentCoefficients(4);
thrustRateNewtonPerSecond = (commandThrustNewton - motorThrustNewton) / ...
    thrustTimeConstantSeconds;
gravityTorqueNewtonMeter = gravityDirectionSign * massKg * ...
    gravityMetersPerSecondSquared * centerOfMassArmMeters * cos(y);
dampingTorqueNewtonMeter = dampingTorqueCoefficient * pitchRate;
thrustTorqueNewtonMeter = thrustDirectionSign * motorMomentArmMeters * ...
    (motorThrustNewton - trimThrustNewton);
pitchAcceleration = (gravityTorqueNewtonMeter - ...
    dampingTorqueNewtonMeter + thrustTorqueNewtonMeter) / ...
    momentInertiaKgMetersSquared;
dx = [pitchRate; pitchAcceleration; thrustRateNewtonPerSecond];
end
