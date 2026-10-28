function tests=test_calibration_resolution
tests=functiontests(localfunctions);
end
function testRejectsCoarseMeasuredResponse(testCase)
u=(1000:5:1060)';
y=[0;0;0;10;10;10;10;20;20;20;20;30;40];
r=ThrustStandCalibrationValidation.assess(u,y);
verifyFalse(testCase,r.Passed);
verifyTrue(testCase,r.RepeatedPositivePlateaus);
verifyEqual(testCase,r.PositivePlateaus.CommandLevels,[4;4]);
end
function testAcceptsSmoothResponseAfterDeadzone(testCase)
r=ThrustStandCalibrationValidation.assess((1000:5:1050)',[0;0;0;0;0;1;2;4;7;11;16]);
verifyTrue(testCase,r.Passed);
end
function testTerminalSaturationAloneDoesNotImplyCoarseResolution(testCase)
r=ThrustStandCalibrationValidation.assess((1000:5:1040)',[0;1;2;3;4;5;5;5;5]);
verifyTrue(testCase,r.Passed);
end
function testAllZeroDataCannotMakeUsableMap(testCase)
r=ThrustStandCalibrationValidation.assess((1000:5:1040)',zeros(9,1));
verifyFalse(testCase,r.Passed);
verifyFalse(testCase,r.UsablePoweredResponse);
end

function testRejectsPlateausWithinScaleResolution(testCase)
r=ThrustStandCalibrationValidation.assess((1000:5:1060)', ...
 [0;0;0;10;11;10;11;20;21;20;21;30;40],MeasurementResolutionGrams=1);
verifyFalse(testCase,r.Passed);
verifyEqual(testCase,height(r.PositivePlateaus),2);
end
