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

function testConfiguredEnergyReserveChangesCommandCeiling(testCase)
[cfg, energy, factor] = fixture();
map = pchip([1000 1100 1200], [0 .7 .85] * energy / factor);
original = AeropendulumStepSafety.select_command(cfg, map);
cfg.safeStep.energyReserveFraction = .1;
selection = AeropendulumStepSafety.select_command(cfg, map);
verifyEqual(testCase, selection.MaximumAllowedMotorWorkJoules, .9 * energy);
verifyEqual(testCase, selection.MaximumBoundedCommandUs, 1200);
verifyGreaterThan(testCase, selection.CommandUs, original.CommandUs);
end

function testConfiguredBackoffChangesAppliedCommand(testCase)
[cfg, energy, factor] = fixture();
map = pchip([1000 1100 1200], [0 .7 .85] * energy / factor);
cfg.safeStep.commandBackoffFraction = .25;
selection = AeropendulumStepSafety.select_command(cfg, map);
verifyEqual(testCase, selection.CommandUs, 1075);
verifyEqual(testCase, selection.MaximumBoundedCommandUs, 1100);
end

function testConfiguredComUncertaintyChangesRestoringEnergy(testCase)
[cfg, energy, factor] = fixture();
map = pchip([1000 1100 1200], [0 .6 .75] * energy / factor);
original = AeropendulumStepSafety.select_command(cfg, map);
cfg.safeStep.centerOfMassArmRelativeUncertainty = .2;
selection = AeropendulumStepSafety.select_command(cfg, map);
verifyEqual(testCase, selection.CenterOfMassArmBoundsMeters, [.060 .090], ...
    'AbsTol', 1e-12);
verifyEqual(testCase, selection.GravityPotentialRiseAtLimitJoules, ...
    energy * 8 / 9, 'RelTol', 1e-12);
verifyLessThan(testCase, selection.CommandUs, original.CommandUs);
end

function testZeroMarginsAreAccepted(testCase)
[cfg, energy, factor] = fixture();
cfg.safeStep.energyReserveFraction = 0;
cfg.safeStep.commandBackoffFraction = 0;
cfg.safeStep.centerOfMassArmRelativeUncertainty = 0;
map = pchip([1000 1100 1200], [0 .7 .85] * energy / factor);
selection = AeropendulumStepSafety.select_command(cfg, map);
verifyEqual(testCase, selection.CommandUs, 1200);
verifyEqual(testCase, selection.CenterOfMassArmBoundsMeters, [.075 .075]);
verifyEqual(testCase, selection.MaximumAllowedMotorWorkJoules, ...
    selection.GravityPotentialRiseAtLimitJoules);
end

function testInvalidMarginFractionsAreRejected(testCase)
settings = ["energyReserveFraction", "commandBackoffFraction", ...
    "centerOfMassArmRelativeUncertainty"];
invalidValues = [-.01, NaN, Inf, 1, 1.1];
errorIds = ["MATLAB:expectedNonnegative", "MATLAB:expectedFinite", ...
    "MATLAB:expectedFinite", "MATLAB:notLess", "MATLAB:notLess"];
for setting = settings
    for index = 1:numel(invalidValues)
        cfg = fixture();
        cfg.safeStep.(setting) = invalidValues(index);
        verifyError(testCase, @() AeropendulumStepSafety.energy_bound(cfg), errorIds(index));
    end
end
end

function [cfg, energy, factor] = fixture()
cfg.rig = struct('massKg', .2, ...
    'centerOfMassArmEstimateMillimeters', 75, 'motorMomentArmMillimeters', 320);
cfg.safeStep = struct('maximumExcursionFromHangingDegrees', 45, ...
    'energyReserveFraction', .2, 'commandBackoffFraction', .15, ...
    'centerOfMassArmRelativeUncertainty', .1);
cfg.actuators = struct('fullScaleLowerLimit', 1000, 'fullScaleUpperLimit', 2000, ...
    'operatingLimitPercent', 20, 'lowerLimit', 1000, 'upperLimit', 1200, ...
    'dataType', 'uint16');
energy = AeropendulumStepSafety.energy_bound(cfg);
factor = .320 * deg2rad(45);
end
