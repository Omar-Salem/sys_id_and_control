function selection = select_aeropendulum_validation_step(cfg, thrustMap)
% Bound motor work against gravitational energy, including thrust uncertainty.
arguments
    cfg struct
    thrustMap struct
end
uncertainty = double(cfg.safeStep.thrustMapRelativeUncertainty);
validateattributes(uncertainty, {'numeric'}, {'scalar', 'finite', 'nonnegative'});
% Scaling all coefficients bounds thrust CHANGE relative to the motor-off value.
upperThrustMap = thrustMap;
upperThrustMap.coefs = (1 + uncertainty) * thrustMap.coefs;
selection = select_safe_aeropendulum_step(cfg, upperThrustMap);
selection.ThrustMapRelativeUncertainty = uncertainty;
selection.Assumptions = selection.Assumptions + ...
    " Thrust change is bounded by (1 + configured relative uncertainty) times the static map; " + ...
    "this allowance must cover calibration error and transient thrust overshoot.";
end
