function tests = test_physics_nlarx
tests = functiontests(localfunctions);
end

function testPhysicalRegressorsFitDelayedNonlinearResponseOnHeldOutData(testCase)
training = dataset(0,0,200);
validation = dataset(2,0,200);
normalization = struct('MotorOffCommandUs',0,'CommandSpanUs',200);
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
    struct('MotorOffCommandUs',0,'CommandSpanUs',200));
verifyNumElements(testCase,regressors,3);
verifyClass(testCase,regressors(1),'linearRegressor');
end

function testFactoryAddsSeparatePhysicsFamilyOnEveryRequestedDelay(testCase)
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
specs = AeropendulumModelCandidates.candidates([1 2],cfg.identification.modelSelection, ...
    [0 3],struct('MotorOffCommandUs',0,'CommandSpanUs',200));
physics = specs(string({specs.Family})=="physics-nlarx");
verifyEqual(testCase,string({physics.Name}),["Physics-informed NLARX order 1 delay 0", ...
    "Physics-informed NLARX order 1 delay 3", "Physics-informed NLARX order 2 delay 0", ...
    "Physics-informed NLARX order 2 delay 3"]);
verifyEqual(testCase,nnz(string({specs.Family})=="nlarx"),0);
end

function testPipelineLongInputHistoryCandidateFitsExtraActuatorMemory(testCase)
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
specs = AeropendulumModelCandidates.candidates(2,cfg.identification.modelSelection,3, ...
    struct('MotorOffCommandUs',0,'CommandSpanUs',200));
spec = specs(string({specs.Name})=="Physics-informed NLARX na 2 nb 4 delay 3");
verifyEqual(testCase,string(spec.Name),"Physics-informed NLARX na 2 nb 4 delay 3");
model = spec.Fit(memory_dataset(0));
validation = memory_dataset(2);
metrics = model_fitting.ModelFitMetrics.evaluate_dataset(validation,model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
verifyEqual(testCase,model.Regressors(1).Lags,{1:2});
verifyEqual(testCase,model.Regressors(2).Lags,{3:6});
end

function testPipelineAddsOutputHistoryForFilteredDynamics(testCase)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
specs=AeropendulumModelCandidates.candidates(2,cfg.identification.modelSelection,3, ...
    struct('MotorOffCommandUs',0,'CommandSpanUs',200));
spec=specs(string({specs.Name})=="Physics-informed NLARX na 3 nb 4 delay 3");
model=spec.Fit(output_memory_dataset(0));
metrics=model_fitting.ModelFitMetrics.evaluate_dataset(output_memory_dataset(2),model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
verifyEqual(testCase,model.Regressors(1).Lags,{1:3});
verifyEqual(testCase,nparams(model,'free'),12);
end

function testEquilibriumRampDoesNotDominateDynamicFit(testCase)
training=dataset(0,0,200);
ramp=iddata(ones(600,1),zeros(600,1),training.Ts);
ramp.ExperimentName={'equilibrium_map_training'};
options=nlarxOptions('Display','off','Focus','simulation');
options.SearchOptions.MaxIterations=15;
model=AeropendulumPhysicsNlarx.fit(merge(training,ramp),2,3, ...
    struct('MotorOffCommandUs',0,'CommandSpanUs',200),options,2);
metrics=model_fitting.ModelFitMetrics.evaluate_dataset(dataset(2,0,200),model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
end

function data = output_memory_dataset(phase)
k=(1:600)';
v=.5+.25*sin(.31*k+phase)+.2*sin(.097*k+.4*phase);
v(1:6)=0; y=zeros(size(v));
for index=7:numel(y)
    y(index)=2*y(index-1)-1.32*y(index-2)+.272*y(index-3)+ ...
        .03*v(index-3)+.015*v(index-6)^2;
end
data=iddata(y,200*v,.02);
end

function data = memory_dataset(phase)
k = (1:600).';
v = .5+.25*sin(.31*k+phase)+.2*sin(.097*k+.4*phase);
v(1:6) = 0; % Motor-off prehistory matches zero-state validation.
y = zeros(size(v));
for index = 7:numel(y)
    y(index)=1.25*y(index-1)-.4*y(index-2)+.03*v(index-3)+.015*v(index-6)^2;
end
data = iddata(y,200*v,.02);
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
