function [bound, budget] = aeropendulum_step_energy_bound(cfg)
% Least restoring potential energy with +/-10% uncertainty in the COM arm.
mass = double(cfg.rig.massKg);
arm = double(cfg.rig.centerOfMassArmEstimateMillimeters) / 1000;
angle = deg2rad(double(cfg.safeStep.maximumExcursionFromHangingDegrees));
validateattributes(mass, {'numeric'}, {'scalar', 'finite', 'positive'});
validateattributes(arm, {'numeric'}, {'scalar', 'finite', 'positive'});
validateattributes(angle, {'numeric'}, {'scalar', 'finite', 'positive', '<', pi/2});
bound = mass * 9.80665 * (0.9 * arm) * (1 - cos(angle));

% Shared acceptance budget for selection, configured-cap audit and suggestion.
reserveFraction = 0.20;
budget = struct('ReserveFraction', reserveFraction, ...
    'CommandBackoffFraction', 0.10, ...
    'MaximumMotorWorkJoules', (1 - reserveFraction) * bound);
end
