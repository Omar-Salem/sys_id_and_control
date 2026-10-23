function tests = test_validation_step_selection
 tests = functiontests(localfunctions);
end

function testUncertaintyReducesStep(testCase)
cfg = config.ProjectConfig.build_cfg(fullfile( ...
    fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
[~, budget] = AeropendulumStepSafety.energy_bound(cfg);
factor = cfg.rig.motorMomentArmMillimeters / 1000 * ...
    deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees);
map = pchip([1000 1100 1200], [0 .5 .9] * budget.MaximumMotorWorkJoules / factor);
cfg.safeStep.thrustMapRelativeUncertainty = 0;
nominal = AeropendulumStepSafety.select_step(cfg, map);
cfg.safeStep.thrustMapRelativeUncertainty = .2;
robust = AeropendulumStepSafety.select_step(cfg, map);
verifyLessThan(testCase, robust.CommandUs, nominal.CommandUs);
verifyLessThanOrEqual(testCase, robust.MotorWorkAtLimitJoules, budget.MaximumMotorWorkJoules);
verifyEqual(testCase, robust.MinimumCenterOfMassArmMeters, ...
    .9 * cfg.rig.centerOfMassArmEstimateMillimeters / 1000, 'AbsTol', 1e-12);
verifyEqual(testCase, robust.ThrustMapRelativeUncertainty, .2);
end
