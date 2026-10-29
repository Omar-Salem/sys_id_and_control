function tests = test_equilibrium_eom
tests = functiontests(localfunctions);
end

function testMotorOffHasNoOnsetTorque(testCase)
[dx,y] = evaluate([0;0;0],0);
verifyEqual(testCase,dx,zeros(3,1));
verifyEqual(testCase,y,0);
[dx,~] = evaluate([0;0;0],90);
verifyEqual(testCase,dx,zeros(3,1));
end

function testPoweredOnsetAndPolynomialDriveActuatorLag(testCase)
% v=.5, deadband=.45, e=.05. Target=-20*(.2+2*.05+3*.05^2).
[dx,~] = evaluate([0;0;-.5],100);
verifyEqual(testCase,dx,[0;-.5;(-6.15+.5)/.2],'AbsTol',1e-12);
end

function testSimulationLoadDoesNotChangeActuatorDynamics(testCase)
[baseline,~] = evaluate([.2;.1;.3],100);
[loaded,~] = evaluate([.2;.1;.3],[100;.25]);
verifyEqual(testCase,loaded-baseline,[0;.25;0],'AbsTol',1e-12);
end

function testSeedUsesTrainingEquilibriaAndNonnegativeRatios(testCase)
[snapshot,sampleRateHz,normalization] = seed_fixture();
[model,calibration] = AeropendulumEquilibriumOde.fixed_model(snapshot,sampleRateHz,normalization);
verifyEqual(testCase,calibration.NormalizedDeadband,.45,'AbsTol',1e-12);
verifyEqual(testCase,calibration.Direction,-1);
verifyGreaterThanOrEqual(testCase,calibration.Coefficients,zeros(3,1));
verifyNumElements(testCase,model.Parameters,6);
verifyEqual(testCase,calibration.GravitySeed,25/cos(.5),'AbsTol',1e-12);
verifyEqual(testCase,model.Parameters(2).Value,2);
verifyEqual(testCase,model.Parameters(6).Value,.1);
verifyEqual(testCase,model.Parameters(6).Minimum,1/sampleRateHz);
verifyEqual(testCase,model.OutputName,snapshot.identification.Training.OutputName);
end

function testProductionFixedCurveKeepsOnlyDynamicsFree(testCase)
[snapshot,sampleRateHz,normalization] = seed_fixture();
[model,~] = AeropendulumEquilibriumOde.fixed_model(snapshot,sampleRateHz,normalization);
verifyTrue(testCase,all([model.Parameters(3:5).Fixed]));
verifyEqual(testCase,nparams(model,'free'),3);
end

function testCalibrationOutsideTrainingIsRejected(testCase)
[snapshot,sampleRateHz,normalization] = seed_fixture();
snapshot.identification.TrainingIncludesEquilibriumMap = false;
verifyError(testCase,@() AeropendulumEquilibriumOde.fixed_model(snapshot,sampleRateHz,normalization), ...
    'AeropendulumOde:CalibrationNotTraining');
end

function [snapshot,sampleRateHz,normalization] = seed_fixture()
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
training = iddata(linspace(0,-.5,100).',linspace(0,140,100).',.005);
normalization = struct('MotorOffCommandUs',0,'CommandSpanUs',200);
dynamics = struct('NaturalFrequencyRadPerSecond',5,'DampingRatio',.2,'YDelta',-.5);
sampleRateHz = cfg.mcu.sampleRateHz;
holds = table(repmat("Ascending",3,1),[1100;1120;1140],[15;25;35],true(3,1), ...
    'VariableNames',{'Direction','CommandUs','AngleFromHangingDegrees','Stable'});
map = struct('Holds',holds,'ReferenceStable',true,'Deadzone',struct('LowerBoundUs',1090));
identification = struct('Training',training,'TrainingIncludesEquilibriumMap',true, ...
    'EquilibriumMap',map,'Coordinates',struct('InputOffsetUs',1000));
snapshot = struct('identification',identification,'systemDynamics',dynamics);
end

function [dx,y] = evaluate(state,command)
data = struct('MotorOffCommandUs',0,'CommandSpanUs',200, ...
    'NormalizedDeadband',.45,'Direction',-1);
[dx,y] = aeropendulum_equilibrium_eom(0,state,command, ...
    20,1,.2,2,3,.2,{data});
end
