function tests = test_thrust_map_models
tests = functiontests(localfunctions);
end

function testOffsetAndRange(testCase)
map = calibration();
verifyEqual(testCase,AeropendulumThrustMapModel.evaluate(map,[0;100;200]),[0;1;4]);
verifyError(testCase,@() AeropendulumThrustMapModel.evaluate(map,201), ...
    'AeropendulumThrustMap:OutsideCalibration');
end

function testMappedOdeRetainsGravityAndLag(testCase)
[dx,y] = aeropendulum_thrust_map_eom(0,[pi/3;2;.5],100,20,1,3,.2,{calibration()});
verifyEqual(testCase,y,pi/3);
verifyEqual(testCase,dx,[2;-20*sin(pi/3)-2+.5;12.5],'AbsTol',1e-12);
end

function testMappedNlarxLearnsDelayedDynamics(testCase)
options = nlarxOptions('Display','off','Focus','simulation');
model = AeropendulumThrustMapModel.fit_nlarx(dataset(0),2,3,calibration(),options);
validation = dataset(2);
metrics = model_fitting.ModelFitMetrics.evaluate_dataset(validation,model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
end

function testLoaderRequiresVerificationAndCoverage(testCase)
path = [tempname '.mat'];
cleanup = onCleanup(@() delete(path)); %#ok<NASGU>
map = calibration();
thrustMapFitNewton = map.FitNewton;
thrustMapValidation = struct('Passed',true);
verificationRecord = struct('Passed',false);
save(path,'thrustMapFitNewton','thrustMapValidation','verificationRecord');
verifyError(testCase,@() AeropendulumThrustMapModel.load(path,1000,{dataset(0)}), ...
    'AeropendulumThrustMap:UnverifiedMap');
verificationRecord.Passed = true;
save(path,'thrustMapFitNewton','thrustMapValidation','verificationRecord');
loaded = AeropendulumThrustMapModel.load(path,1000,{dataset(0)});
verifyEqual(testCase,loaded.FitNewton,thrustMapFitNewton);
verifyError(testCase,@() AeropendulumThrustMapModel.load(path,1200,{dataset(0)}), ...
    'AeropendulumThrustMap:OutsideCalibration');
end

function testCandidateFactoryExcludesStaticMapModels(testCase)
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
training = dataset(0);
dynamics = struct('NaturalFrequencyRadPerSecond',4,'DampingRatio',.2);
data = struct('MotorOffCommandUs',0,'CommandSpanUs',200,'ThrustMap',calibration());
initial = AeropendulumModelInitializer().run(cfg,dynamics,data,training);
data.ThrustMapInitialModel = AeropendulumThrustMapModel.initialize(initial,data.ThrustMap,training);
verifyNumElements(testCase,data.ThrustMapInitialModel.Parameters,4);
specs = AeropendulumModelInitializer.candidates(initial,[1 2],cfg.identification.modelSelection,[0 3],data);
verifyEqual(testCase,nnz(string({specs.Family})=="thrust-map-idnlgrey"),0);
verifyEqual(testCase,nnz(string({specs.Family})=="thrust-map-nlarx"),0);
end

function map = calibration()
map = struct('FitNewton',pchip([1000 1100 1200],[0 1 4]),'InputOffsetUs',1000);
end

function data = dataset(phase)
k = (1:600).';
u = 100+70*sin(.31*k+phase)+25*sin(.097*k+.4*phase);
f = AeropendulumThrustMapModel.evaluate(calibration(),u);
y = zeros(size(u));
for index = 4:numel(y)
    y(index) = 1.25*y(index-1)-.4*y(index-2)+.03*f(index-3);
end
data = iddata(y,u,.02);
end
