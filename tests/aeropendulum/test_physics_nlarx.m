function tests = test_physics_nlarx
tests = functiontests(localfunctions);
end

function testPhysicalRegressorsFitDelayedNonlinearResponseOnHeldOutData(testCase)
training = dataset(0,0,200);
validation = dataset(2,0,200);
normalization = struct('MotorOffCommandUs',0,'CommandSpanUs',200, ...
    'ThrustMap',[],'ThrustMapInitialModel',[]);
options = nlarxOptions('Display','off','Focus','simulation');
options.SearchOptions.MaxIterations = 15;
model = AeropendulumPhysicsNlarx.fit(training,2,3,normalization,options);
metrics = model_fitting.ModelFitMetrics.evaluate_dataset(validation,model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
verifyClass(testCase,model.OutputFcn,'idLinear');
verifyTrue(testCase,contains(string(model.Notes{1}),'Small-angle'));
end

function testCommandNormalizationPreservesPhysicalFitAcrossUnits(testCase)
options = nlarxOptions('Display','off','Focus','simulation');
options.SearchOptions.MaxIterations = 15;
% Operational identification data is already expressed above motor-off.
model = AeropendulumPhysicsNlarx.fit(dataset(0,0,10),2,3, ...
    struct('MotorOffCommandUs',0,'CommandSpanUs',10),options);
metrics = model_fitting.ModelFitMetrics.evaluate_dataset(dataset(2,0,10), ...
    model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
end

function testSmallAngleFeaturesDoNotFitIndependentSineCoefficient(testCase)
data = dataset(0,0,200);
verifyLessThan(testCase,max(abs(data.OutputData)),.2);
regressors = AeropendulumPhysicsNlarx.regressors(data,2,3, ...
    struct('MotorOffCommandUs',0,'CommandSpanUs',200, ...
    'ThrustMap',[],'ThrustMapInitialModel',[]));
verifyNumElements(testCase,regressors,3);
verifyClass(testCase,regressors(1),'linearRegressor');
end

function testFactoryAddsSeparatePhysicsFamilyOnEveryRequestedDelay(testCase)
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
specs = AeropendulumModelInitializer.candidates([], [1 2],cfg.identification.modelSelection, ...
    [0 3],struct('MotorOffCommandUs',0,'CommandSpanUs',200, ...
    'ThrustMap',[],'ThrustMapInitialModel',[]));
physics = specs(string({specs.Family})=="physics-nlarx");
verifyEqual(testCase,string({physics.Name}),["Physics-informed NLARX order 1 delay 0", ...
    "Physics-informed NLARX order 1 delay 3", "Physics-informed NLARX order 2 delay 0", ...
    "Physics-informed NLARX order 2 delay 3"]);
verifyEqual(testCase,nnz(string({specs.Family})=="nlarx"),4);
end

function data = dataset(phase,off,span)
k = (1:600).';
v = .5+.35*sin(.31*k+phase)+.15*sin(.097*k+.4*phase);
y = zeros(size(v));
for index = 4:numel(y)
    delayed = v(index-3);
    y(index) = 1.25*y(index-1)-.4*y(index-2)-.1*sin(y(index-1)) + ...
        .03*delayed+.015*delayed^2;
end
data = iddata(y,off+span*v,.02);
end
