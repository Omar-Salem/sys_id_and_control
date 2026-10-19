% AEROPENDULUM_EOM Evaluate the continuous-time aeropendulum model for idnlgrey.
% idnlgrey model-file parameter arguments after t, x, and u, in order:
%   t                           Scalar time in seconds (unused).
%   x                           3-by-1 state [angleRad; angularRateRadPerSecond;
%                               thrustChangeFromTrimNewton].
%   u                           ESC command in us; scalar or vector, first value used.
%   dampingTorqueCoefficient    p1; estimated scalar in N*m*s/rad.
%   thrustTimeConstantSeconds   p2; estimated positive scalar in seconds.
%   thrustGainNewtonPerMicrosecond p3; estimated local thrust gain in N/us.
%   massKg                      p4; fixed scalar moving-rig mass in kg.
%   centerOfMassArmMeters       p5; fixed pivot-to-COM distance in m.
%   momentInertiaKgMetersSquared p6; fixed inertia about pivot in kg*m^2.
%   motorMomentArmMeters        p7; fixed pivot-to-thrust distance in m.
%   inputTrimUs                 p8; fixed ESC command at trim in us.
% Preconditions: validate the input command range and fixed arguments before
% estimation. Set p4-p8 Fixed=true. Constrain p1 >= 0, p2 > 0, and p3 >= 0.
% Outputs:
%   dx                          3-by-1 state derivative [angleRate;
%                               angularAcceleration; thrustChangeRate].
%   y                           Scalar measured angle in radians.
% Torque balance:
%   J*angleAcceleration = gravitySign*m*g*lCOM*cos(angle) - damping*angleRate
%                          + thrustSign*motorArm*thrustChangeFromTrim.
%   thrustChangeRate = (gain*(command-inputTrim)-thrustChangeFromTrim)/tau.
function [dx, y] = aeropendulum_eom( ...
        ~, x, u, dampingTorqueCoefficient, thrustTimeConstantSeconds, ...
        thrustGainNewtonPerMicrosecond, massKg, centerOfMassArmMeters, ...
        momentInertiaKgMetersSquared, motorMomentArmMeters, inputTrimUs)
y = x(1);
pitchRate = x(2);
thrustChangeFromTrimNewton = x(3);
commandUs = u(1);
commandThrustChangeNewton = thrustGainNewtonPerMicrosecond * ...
    (commandUs - inputTrimUs);
thrustChangeRateNewtonPerSecond = ...
    (commandThrustChangeNewton - thrustChangeFromTrimNewton) / ...
    thrustTimeConstantSeconds;
% Hard-coded torque direction multipliers for this coordinate convention.
% Horizontal is sensor zero, positive pitch is counterclockwise; verify that
% positive thrust acts in the assumed negative pitch direction on the rig.
gravityDirectionSign = -1;
thrustDirectionSign = -1;
gravityMetersPerSecondSquared = 9.80665;
gravityTorqueNewtonMeter = gravityDirectionSign * massKg * ...
    gravityMetersPerSecondSquared * centerOfMassArmMeters * cos(y);
dampingTorqueNewtonMeter = dampingTorqueCoefficient * pitchRate;
thrustTorqueNewtonMeter = thrustDirectionSign * motorMomentArmMeters * ...
    thrustChangeFromTrimNewton;
pitchAcceleration = (gravityTorqueNewtonMeter - ...
    dampingTorqueNewtonMeter + thrustTorqueNewtonMeter) / ...
    momentInertiaKgMetersSquared;
dx = [pitchRate; pitchAcceleration; thrustChangeRateNewtonPerSecond];
end
