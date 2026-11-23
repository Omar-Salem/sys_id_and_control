function tests = test_physics_nlarx
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
options=nlarxOptions('Display','off','Focus','simulation');
options.SearchOptions.MaxIterations=1;
mechanics=struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24, ...
    'SampleTimeSeconds',.02,'Accepted',true);
modelData=struct('Mechanics',mechanics,'MotorOffCommandUs',0, ...
    'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200));
training=merge(dataset(0,200,0),dataset(1,200,0));
testCase.TestData.Model=AeropendulumPhysicsNlarx.fit_bounded(training,3,modelData,options);
testCase.TestData.ModelData=modelData;
end

function testFactoryEnforcesMechanicalOrderAndIncludesEveryDelay(testCase)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
specs=AeropendulumModelCandidates.candidates(cfg.identification.modelSelection,[0 3], ...
    struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200)));
physics=specs(string({specs.Family})=="physics-nlarx");
verifyEqual(testCase,string({physics.Name}),["Bounded physics-informed NLARX delay 0", ...
    "Bounded physics-informed NLARX delay 3"]);
verifyEqual(testCase,numel(specs),2);
end

function testBoundedStructurePreservesPassiveMechanics(testCase)
model=testCase.TestData.Model;
verifyClass(testCase,model.OutputFcn,'idLinear');
verifyEqual(testCase,nparams(model,'free'),11);
verifyEqual(testCase,model.OutputFcn.LinearFcn.Value(1:3),[1 1.2 24]);
verifyFalse(testCase,any(model.OutputFcn.LinearFcn.Free(1:3)));
verifyEqual(testCase,model.OutputFcn.Offset.Value,0);
verifyFalse(testCase,model.OutputFcn.Offset.Free);
verifyEqual(testCase,model.Normalization.OutputCenter,0);
passive=iddata(sin((1:100)'*.1),zeros(100,1),.02);
values=getreg(model,passive,'z');values=values{:,:};
verifyEqual(testCase,values(:,4:end),zeros(100,11));
verifyEqual(testCase,values(2,3),-.02^2*sin(passive.OutputData(1)),'AbsTol',1e-12);
end

function testUnacceptedMechanicalEvidenceCannotFitPoweredModel(testCase)
options=nlarxOptions('Display','off','Focus','simulation');
modelData=testCase.TestData.ModelData;
modelData.Mechanics.Accepted=false;
verifyError(testCase,@() AeropendulumPhysicsNlarx.fit_bounded(dataset(0,200,0),3, ...
    modelData,options),'AeropendulumPhysicsNlarx:MechanicalEvidence');
end

function testRecordedOutOfRangeCommandsAreRejectedBeforeFitting(testCase)
options=nlarxOptions('Display','off','Focus','simulation');
data=merge(iddata(zeros(10,1),201*ones(10,1),.02),dataset(0,200,0));
verifyError(testCase,@() AeropendulumPhysicsNlarx.fit_bounded(data,3, ...
    testCase.TestData.ModelData,options),'AeropendulumPhysicsNlarx:ThrustMapRange');
end

function data=dataset(phase,span,actuatorPole)
k=(1:1600)';sampleTime=.02;
v=.5+.35*sin(.013*k+phase)+.15*sin(.037*k+.4*phase);
v(1:30)=0;y=zeros(size(v));actuator=0;
map=thrust_map(span);
for index=4:numel(y)
    force=-ppval(map,span*v(index-3));
    actuator=actuatorPole*actuator+(1-actuatorPole)*force;
    y(index)=2*y(index-1)-y(index-2)-1.2*sampleTime*(y(index-1)-y(index-2)) ...
        -24*sampleTime^2*sin(y(index-1))+sampleTime^2*actuator;
end
data=iddata(y,span*v,sampleTime);
end

function map=thrust_map(span)
commands=[0 .2 .3 .5 .75 1];
effective=max(0,commands-.2);
map=pchip(span*commands,16*effective+8*effective.^2);
end

function testThrustMapRejectsExtrapolation(testCase)
map=thrust_map(200);
verifyError(testCase,@() AeropendulumPhysicsNlarx.thrust_values([-1 0],map), ...
    'AeropendulumPhysicsNlarx:ThrustMapRange');
verifyError(testCase,@() AeropendulumPhysicsNlarx.thrust_values([0 201],map), ...
    'AeropendulumPhysicsNlarx:ThrustMapRange');
end

function testEstimatorBoundaryPerturbationPreservesPolynomialSlope(testCase)
map=thrust_map(200);
model=testCase.TestData.Model;
force=model.Regressors(6).VariablesToRegressorFcn;
probe=200*(1+sqrt(eps));
verifyEqual(testCase,force(0,probe),model.Ts^2*ppval(map,probe),'AbsTol',1e-12);
verifyGreaterThan(testCase,force(0,probe),force(0,200));
verifyError(testCase,@() AeropendulumPhysicsNlarx.thrust_values(probe,map), ...
    'AeropendulumPhysicsNlarx:ThrustMapRange');
end

function testSavedModelRetainsCalibration(testCase)
model=testCase.TestData.Model;
data=dataset(2,200,0);
path=[tempname '.mat'];
cleanup=onCleanup(@() delete(path));
save(path,'model');
saved=load(path,'model');
verifyEqual(testCase,saved.model.UserData.ThrustMapNewton,thrust_map(200));
verifyEqual(testCase,sim(saved.model,data).OutputData,sim(model,data).OutputData,'AbsTol',1e-12);
end

function testShiftedCalibrationPreservesThrustBelowArmResponseThreshold(testCase)
map=thrust_map(200);
absoluteMap=map;
absoluteMap.breaks=map.breaks+1000;
shiftedMap=absoluteMap;
shiftedMap.breaks=absoluteMap.breaks-1000;
commands=[0;40;60;100;200];
verifyEqual(testCase,AeropendulumPhysicsNlarx.thrust_values(commands,shiftedMap), ...
    ppval(absoluteMap,commands+1000),'AbsTol',1e-12);
force=testCase.TestData.Model.Regressors(6).VariablesToRegressorFcn;
verifyGreaterThan(testCase,force(0,60),0);
verifyEqual(testCase,force(zeros(size(commands)),commands), ...
    .02^2*ppval(map,commands),'AbsTol',1e-12);
end
