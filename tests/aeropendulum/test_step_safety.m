function tests = test_step_safety
% Run after setup_sys_id_paths: runtests('tests/aeropendulum'). No hardware.
tests = functiontests(localfunctions);
end

function testFeasibleLimitAndBoundedSelection(testCase)
[cfg, energy, factor] = fixture();
cfg.actuators.upperLimit = 1100;
cfg.actuators.operatingLimitPercent = 10;
map = pchip([1000 1100 1200 1300], [0 .5 1.1 1.5] * energy / factor);
selection = AeropendulumStepSafety.select_command(cfg, map);
verifyEqual(testCase, selection.CommandUs, 1085);
end

function testReserveRejectsFormerlyAcceptedCommand(testCase)
[cfg, energy, factor] = fixture();
map = pchip([1000 1100 1200], [0 .7 .85] * energy / factor);
selection = AeropendulumStepSafety.select_command(cfg, map);
verifyEqual(testCase, selection.CommandUs, 1085);
verifyEqual(testCase, selection.EnergyReserveFraction, .2);
verifyEqual(testCase, selection.MaximumBoundedCommandUs, 1100);
verifyEqual(testCase, selection.CommandBackoffFraction, .15);
verifyEqual(testCase, selection.MaximumAllowedMotorWorkJoules, ...
    .8 * energy);
verifyEqual(testCase, selection.CandidateTable.IsWithinWorkEnergyBound, [true; false]);
verifyLessThanOrEqual(testCase, selection.MotorWorkAtLimitJoules, .8*energy);
end

function testReserveRejectsAllCandidates(testCase)
[cfg, energy, factor] = fixture();
map = pchip([1000 1100 1200], [0 .85 .95] * energy / factor);
verifyError(testCase, @() AeropendulumStepSafety.select_command(cfg, map), ...
    'AeropendulumStep:NoCommandWithinWorkEnergyBound');
end

function testSelectionIncludesInteriorPeak(testCase)
[cfg, energy, factor] = fixture();
% Peak work is 0.9*energy although both endpoints have zero thrust.
map = mkpp([1000 1200], [-.00009 .018 0] * energy / factor);
verifyError(testCase, @() AeropendulumStepSafety.select_command(cfg, map), ...
    'AeropendulumStep:NoCommandWithinWorkEnergyBound');
end

function [cfg, energy, factor] = fixture()
cfg.rig = struct('massKg', .2, ...
    'centerOfMassArmEstimateMillimeters', 75, 'motorMomentArmMillimeters', 320);
cfg.safeStep = struct('maximumExcursionFromHangingDegrees', 45);
cfg.actuators = struct('fullScaleLowerLimit', 1000, 'fullScaleUpperLimit', 2000, ...
    'operatingLimitPercent', 20, 'lowerLimit', 1000, 'upperLimit', 1200, ...
    'dataType', 'uint16');
energy = AeropendulumStepSafety.energy_bound(cfg);
factor = .320 * deg2rad(45);
end
