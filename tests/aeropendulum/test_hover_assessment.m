function tests = test_hover_assessment
tests = functiontests(localfunctions);
end

function testHorizontalTorqueBalanceIncludesUncertainty(testCase)
cfg = fixture();
required = cfg.rig.massKg * 9.80665 * .144 / .3195;
map = pchip([1000, 1100, 1200], [0, required, 2 * required]);
result = AeropendulumHoverAssessment.assess(cfg, map);
verifyEqual(testCase, result.NominalRequiredThrustNewton, required, 'RelTol', 1e-12);
verifyEqual(testCase, result.ConservativeRequiredThrustNewton, 1.1 * required, 'RelTol', 1e-12);
verifyEqual(testCase, result.MaximumConservativeThrustNewton, 1.6 * required, 'RelTol', 1e-12);
verifyEqual(testCase, result.NominalHoverCommandUs, 1100);
verifyEqual(testCase, result.ConservativeHoverCommandUs, 1138);
verifyTrue(testCase, result.ConservativeTorqueBalanceFeasible);
verifyFalse(testCase, result.DynamicHoverDemonstrated);
end

function testNominalCapabilityDoesNotCertifyConservativeCapability(testCase)
cfg = fixture();
required = cfg.rig.massKg * 9.80665 * .144 / .3195;
map = pchip([1000, 1200], [0, 1.2 * required]);
result = AeropendulumHoverAssessment.assess(cfg, map);
verifyTrue(testCase, result.NominalTorqueBalanceFeasible);
verifyFalse(testCase, result.ConservativeTorqueBalanceFeasible);
verifyTrue(testCase, isnan(result.ConservativeHoverCommandUs));
verifyLessThan(testCase, result.ConservativeTorqueMarginNewtonMeter, 0);
end

function testActuatorLimitRestrictsCapability(testCase)
cfg = fixture();
required = cfg.rig.massKg * 9.80665 * .144 / .3195;
map = pchip([1000, 1200, 2000], [0, .3 * required, 3 * required]);
result = AeropendulumHoverAssessment.assess(cfg, map);
verifyEqual(testCase, result.EvaluatedCommandLimitsUs, [1000, 1200]);
verifyEqual(testCase, result.MaximumMappedThrustNewton, .3 * required, 'RelTol', 1e-12);
verifyFalse(testCase, result.NominalTorqueBalanceFeasible);
verifyTrue(testCase, isnan(result.NominalHoverCommandUs));
end

function testMapLimitIsNotExtrapolated(testCase)
cfg = fixture();
required = cfg.rig.massKg * 9.80665 * .144 / .3195;
map = pchip([1000, 1100], [0, .5 * required]);
result = AeropendulumHoverAssessment.assess(cfg, map);
verifyEqual(testCase, result.EvaluatedCommandLimitsUs, [1000, 1100]);
verifyEqual(testCase, result.MaximumThrustCommandUs, 1100);
verifyFalse(testCase, result.NominalTorqueBalanceFeasible);
end

function testInteriorMappedPeakCanSupplyHorizontalTorque(testCase)
cfg = fixture();
required = cfg.rig.massKg * 9.80665 * .144 / .3195;
map = pchip([1000, 1100, 1200], [0, 2 * required, .5 * required]);
result = AeropendulumHoverAssessment.assess(cfg, map);
verifyEqual(testCase, result.MaximumThrustCommandUs, 1100);
verifyTrue(testCase, result.ConservativeTorqueBalanceFeasible);
end

function testThrustIsReferencedToMotorOff(testCase)
cfg = fixture();
map = pchip([1000, 1200], [10, 10.1]);
result = AeropendulumHoverAssessment.assess(cfg, map);
verifyEqual(testCase, result.MaximumMappedThrustNewton, .1, 'AbsTol', 1e-12);
verifyFalse(testCase, result.NominalTorqueBalanceFeasible);
end

function testEnergyBackoffDoesNotLimitHorizontalCapability(testCase)
cfg = fixture();
map = pchip([1000, 1200], [0, 3]);
original = AeropendulumHoverAssessment.assess(cfg, map);
cfg.safeStep.energyReserveFraction = .99;
cfg.safeStep.commandBackoffFraction = .99;
result = AeropendulumHoverAssessment.assess(cfg, map);
verifyEqual(testCase, result, original);
end

function testBaselineOutsideMapIsRejected(testCase)
cfg = fixture();
map = pchip([1010, 1200], [0, 3]);
verifyError(testCase, @() AeropendulumHoverAssessment.assess(cfg, map), ...
    'AeropendulumHover:MapCoverage');
end

function cfg = fixture()
cfg.rig = struct('massKg', .292, 'centerOfMassArmEstimateMillimeters', 144, ...
    'motorMomentArmMillimeters', 319.5);
cfg.safeStep = struct('centerOfMassArmRelativeUncertainty', .1, ...
    'thrustMapRelativeUncertainty', .2, 'energyReserveFraction', .2, ...
    'commandBackoffFraction', .3);
cfg.actuators = struct('lowerLimit', 1000, 'upperLimit', 1200, 'dataType', 'uint16');
end
