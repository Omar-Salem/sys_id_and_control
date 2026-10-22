function audit = audit_aeropendulum_operating_limit(cfg, thrustMap)
% Audit all commands up to the cap, including interior polynomial extrema.
% Recommendation reserves 20% of the worst-case restoring energy.
actuator = cfg.actuators(1);
baseline = double(signals.ActuatorInput.lower_limit(actuator));
upper = double(signals.ActuatorInput.upper_limit(actuator));
[energyBound, budget] = aeropendulum_step_energy_bound(cfg);
angle = deg2rad(double(cfg.safeStep.maximumExcursionFromHangingDegrees));
motorArm = double(cfg.rig.motorMomentArmMillimeters) / 1000;
validateattributes(motorArm, {'numeric'}, {'scalar', 'finite', 'positive'});
if thrustMap.dim ~= 1 || any(~isfinite(thrustMap.coefs(:)))
    error("AeropendulumAudit:InvalidThrustMap", ...
        "A finite scalar thrust map is required.");
end
reserveFraction = budget.ReserveFraction;
configuredWork = maximum_aeropendulum_step_work(thrustMap, baseline, upper, motorArm * angle);
mapCoversConfiguredRange = isfinite(configuredWork);
feasible = mapCoversConfiguredRange && configuredWork <= budget.MaximumMotorWorkJoules;
recommendedPercent = NaN;
recommendedCommand = NaN;
recommendedWork = NaN;
% Check complete intervals, so a nonmonotonic map cannot hide a larger thrust.
for percent = 1:100
    candidate = actuator;
    candidate.operatingLimitPercent = percent;
    candidateConfig = config.ActuatorLimits.resolve(struct( ...
        "actuators", rmfield(candidate, {'lowerLimit', 'upperLimit'})));
    candidate = candidateConfig.actuators;
    command = double(signals.ActuatorInput.upper_limit(candidate));
    work = maximum_aeropendulum_step_work(thrustMap, baseline, command, motorArm * angle);
    if isfinite(work) && work <= budget.MaximumMotorWorkJoules
        recommendedPercent = percent;
        recommendedCommand = command;
        recommendedWork = work;
    end
end
% Apply the same post-calculation back-off to the suggested operating span.
if isfinite(recommendedPercent)
    recommendedPercent = floor((1 - budget.CommandBackoffFraction) * recommendedPercent);
    if recommendedPercent >= 1
        candidate = actuator;
        candidate.operatingLimitPercent = recommendedPercent;
        candidateConfig = config.ActuatorLimits.resolve(struct( ...
            "actuators", rmfield(candidate, {'lowerLimit', 'upperLimit'})));
        recommendedCommand = double(signals.ActuatorInput.upper_limit(candidateConfig.actuators));
        recommendedWork = maximum_aeropendulum_step_work( ...
            thrustMap, baseline, recommendedCommand, motorArm * angle);
    else
        recommendedPercent = NaN;
        recommendedCommand = NaN;
        recommendedWork = NaN;
    end
end
status = "Exceeds step energy budget including reserve";
if ~mapCoversConfiguredRange
    status = "Not assessable: configured range is outside thrust-map coverage";
elseif feasible
    status = "Feasible under conservative step assumptions";
end
audit = struct("ConfiguredOperatingLimitPercent", actuator.operatingLimitPercent, ...
    "ConfiguredUpperCommandUs", upper, "MapCoversConfiguredRange", ...
    mapCoversConfiguredRange, "IsFeasible", feasible, "Status", status, ...
    "GravityPotentialRiseAtLimitJoules", energyBound, ...
    "MaximumAllowedMotorWorkJoules", budget.MaximumMotorWorkJoules, ...
    "EnergyReserveFraction", budget.ReserveFraction, ...
    "ConfiguredMaximumMotorWorkJoules", configuredWork, ...
    "ConfiguredEnergyMarginJoules", energyBound - configuredWork, ...
    "RecommendedOperatingLimitPercent", recommendedPercent, ...
    "RecommendedUpperCommandUs", recommendedCommand, ...
    "RecommendedMaximumMotorWorkJoules", recommendedWork, ...
    "RecommendationEnergyReserveFraction", reserveFraction, ...
    "CommandBackoffFraction", budget.CommandBackoffFraction, ...
    "Assumptions", "Independent step from hanging rest; no thrust overshoot; " + ...
    "constant thrust moment arm; motor-off thrust negligible; " + ...
    "COM arm at 90% of estimate; not a bound for repeated excitation.");
end
