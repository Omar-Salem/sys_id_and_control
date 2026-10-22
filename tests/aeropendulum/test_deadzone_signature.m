function tests = test_deadzone_signature
 tests = functiontests(localfunctions);
end

function testStepSettingsDoNotInvalidateDeadzone(testCase)
cfg = config.ProjectConfig.build_cfg(fullfile( ...
    fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
original = aeropendulum_deadzone_signature(cfg);
cfg.safeStep.thrustMapRelativeUncertainty = .9;
cfg.safeStep.maximumExcursionFromHangingDegrees = 30;
cfg.rig.centerOfMassArmEstimateMillimeters_comment = "Changed comment";
cfg.mcu.host = "new-host.local";
verifyEqual(testCase, aeropendulum_deadzone_signature(cfg), original);
end

function testMeasurementChangesInvalidateDeadzone(testCase)
cfg = config.ProjectConfig.build_cfg(fullfile( ...
    fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
original = aeropendulum_deadzone_signature(cfg);
changed = cfg;
changed.power.supplyVoltageVolts = cfg.power.supplyVoltageVolts + 1;
verifyNotEqual(testCase, aeropendulum_deadzone_signature(changed), original);
changed = cfg;
changed.validation.movementDiscovery.minimumMovementDegrees = 1;
verifyNotEqual(testCase, aeropendulum_deadzone_signature(changed), original);
changed = cfg;
changed.rig.massKg = cfg.rig.massKg + .1;
verifyNotEqual(testCase, aeropendulum_deadzone_signature(changed), original);
end
