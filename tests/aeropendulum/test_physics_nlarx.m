function tests = test_physics_nlarx
tests = functiontests(localfunctions);
end

function testTorqueBalanceFitsNonlinearHeldOutResponse(testCase)
[model,validation]=fit_fixture(2,2,0);
metrics=model_fitting.ModelFitMetrics.evaluate_dataset(validation,model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
verifyGreaterThan(testCase,max(abs(validation.OutputData)),deg2rad(30));
verifyClass(testCase,model.OutputFcn,'idLinear');
verifyEqual(testCase,model.OutputFcn.LinearFcn.Value(1),1);
verifyFalse(testCase,model.OutputFcn.LinearFcn.Free(1));
verifyEqual(testCase,model.OutputFcn.Offset.Value,0);
verifyFalse(testCase,model.OutputFcn.Offset.Free);
verifyEqual(testCase,model.Normalization.OutputCenter,0);
verifyEqual(testCase,model.OutputFcn.LinearFcn.Value(2:3),[1.2 24],'AbsTol',1e-5);
end

function testPoweredHistoryCannotChangePassiveMechanics(testCase)
[model,validation]=fit_fixture(3,4,.9);
metrics=model_fitting.ModelFitMetrics.evaluate_dataset(validation,model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,80);
verifyEqual(testCase,model.Regressors(2).Lags,{1,2});
verifyEqual(testCase,model.Regressors(3).Lags,{2,3,3});
verifyEqual(testCase,model.Regressors(4).Lags,{1});
verifyEqual(testCase,model.OutputFcn.LinearFcn.Value([2 4]),[1.2 24]);
verifyFalse(testCase,any(model.OutputFcn.LinearFcn.Free([1 2 4])));
passive=iddata(sin((1:100)'*.1),zeros(100,1),.02);
values=getreg(model,passive,'z');values=values{:,:};
verifyEqual(testCase,values(:,[3 5]),zeros(100,2));
end

function testSpacedCommandMemoryRetainsFixedPassiveMechanics(testCase)
options=nlarxOptions('Display','off','Focus','simulation');
options.SearchOptions.MaxIterations=1;
mechanics=struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24, ...
    'SampleTimeSeconds',.02,'Accepted',true);
modelData=struct('Mechanics',mechanics,'MotorOffCommandUs',0, ...
    'DeadzoneCommandUs',40,'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200));
model=AeropendulumPhysicsNlarx.fit_with_command_memory(dataset(0,200,.9),3,3,modelData,options,4);
verifyEqual(testCase,model.OutputFcn.LinearFcn.Value([1 2 4]),[1 1.2 24]);
verifyFalse(testCase,any(model.OutputFcn.LinearFcn.Free([1 2 4])));
verifyEqual(testCase,model.OutputFcn.Offset.Value,0);
verifyEqual(testCase,model.Regressors(end).Lags,{[7 13 23 43]});
passive=iddata(sin((1:100)'*.1),zeros(100,1),.02);
values=getreg(model,passive,'z');values=values{:,:};
verifyEqual(testCase,values(:,end-3:end),zeros(100,4));
verifyTrue(testCase,all(model.OutputFcn.LinearFcn.Free(end-3:end)));
end

function testRegressorsPreserveNonlinearGravityAndZeroThrustBelowDeadzone(testCase)
data=iddata([-pi/2;-.4;0;0;0],[0;20;40;60;100],.02);
normalization=struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneCommandUs',40,'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200));
regressors=AeropendulumPhysicsNlarx.regressors(data,2,1,normalization,1);
model=idnlarx(data.OutputName,data.InputName,regressors,idLinear,'Ts',data.Ts);
values=getreg(model,data,'z');values=values{:,:};
verifyEqual(testCase,values(2,3),data.Ts^2,'AbsTol',1e-12);
verifyEqual(testCase,values(1:4,4),zeros(4,1));
verifyGreaterThan(testCase,values(5,4),0);
verifyEqual(testCase,values(5,4),data.Ts^2*ppval(thrust_map(200),60),'AbsTol',1e-12);
end

function testCommandUnitsPreservePhysicalFit(testCase)
options=nlarxOptions('Display','off','Focus','simulation');
options.SearchOptions.MaxIterations=15;
training=dataset(0,10,0);
model=AeropendulumPhysicsNlarx.fit(training,2,3, ...
    struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneCommandUs',2,'CommandSpanUs',10,'ThrustMapNewton',thrust_map(10)),options,2);
validation=dataset(2,10,0);
metrics=model_fitting.ModelFitMetrics.evaluate_dataset(validation,model,compareOptions('InitialCondition','z'));
verifyGreaterThan(testCase,metrics.MinimumFitPercent,99);
end

function testFactoryEnforcesMechanicalOrderAndIncludesEveryDelay(testCase)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
specs=AeropendulumModelCandidates.candidates([1 2],cfg.identification.modelSelection,[0 3], ...
    struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneBoundsUs',[40 40],'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200)));
physics=specs(startsWith(string({specs.Family}),"physics-nlarx deadzone"));
verifyEqual(testCase,string({physics.Name}),["Physics-informed NLARX order 2 delay 0 deadzone 40 us above motor-off", ...
    "Physics-informed NLARX order 2 delay 3 deadzone 40 us above motor-off"]);
verifyEqual(testCase,numel(specs),10);
end

function testFactoryFitsBothBracketEndpointsWithTheirOwnThreshold(testCase)
settings=struct('maximumFitIterations',1);
specs=AeropendulumModelCandidates.candidates(2,settings,3, ...
    struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneBoundsUs',[40 41],'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200)));
verifyEqual(testCase,numel(specs),10);
verifyEqual(testCase,numel(unique(string({specs.Family}))),6);
training=dataset(0,200,0);
lower=specs(1).Fit(training);
upper=specs(6).Fit(training);
verifyEqual(testCase,lower.UserData.DeadzoneCommandUs,40);
verifyEqual(testCase,upper.UserData.DeadzoneCommandUs,41);
end

function testReversedDeadzoneBracketIsRejected(testCase)
verifyError(testCase,@() AeropendulumModelCandidates.candidates(2, ...
    struct('maximumFitIterations',1),3, ...
    struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneBoundsUs',[41 40],'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200))), ...
    'AeropendulumModelCandidates:DeadzoneBounds');
end

function testFirstOrderMechanicsAreRejected(testCase)
data=dataset(0,200,0);
verifyError(testCase,@() AeropendulumPhysicsNlarx.regressors(data,1,3, ...
    struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneCommandUs',40,'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200)),1), ...
    'MATLAB:notGreaterEqual');
end

function testUnacceptedMechanicalEvidenceCannotFitPoweredModel(testCase)
options=nlarxOptions('Display','off','Focus','simulation');
mechanics=struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24, ...
    'SampleTimeSeconds',.02,'Accepted',false);
modelData=struct('Mechanics',mechanics,'MotorOffCommandUs',0, ...
    'DeadzoneCommandUs',40,'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200));
verifyError(testCase,@() AeropendulumPhysicsNlarx.fit(dataset(0,200,0),2,3, ...
    modelData,options,2),'AeropendulumPhysicsNlarx:MechanicalEvidence');
end

function [model,validation]=fit_fixture(order,inputOrder,actuatorPole)
options=nlarxOptions('Display','off','Focus','simulation');
options.SearchOptions.MaxIterations=15;
model=AeropendulumPhysicsNlarx.fit(dataset(0,200,actuatorPole),order,3, ...
    struct('Mechanics',struct('DampingPerSecond',1.2,'GravityPerSecondSquared',24,'SampleTimeSeconds',.02,'Accepted',true),'MotorOffCommandUs',0,'DeadzoneCommandUs',40,'CommandSpanUs',200,'ThrustMapNewton',thrust_map(200)),options,inputOrder);
validation=dataset(2,200,actuatorPole);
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
commands=[0;40;60;100;200];
data=iddata(zeros(size(commands)),commands,.02);
modelData=struct('MotorOffCommandUs',0,'DeadzoneCommandUs',100,'ThrustMapNewton',map);
regressors=AeropendulumPhysicsNlarx.regressors(data,2,0,modelData,1);
force=regressors(end).VariablesToRegressorFcn;
probe=200*(1+sqrt(eps));
verifyEqual(testCase,force(probe),data.Ts^2*ppval(map,probe),'AbsTol',1e-12);
verifyGreaterThan(testCase,force(probe),force(200));
verifyError(testCase,@() AeropendulumPhysicsNlarx.thrust_values(probe,map), ...
    'AeropendulumPhysicsNlarx:ThrustMapRange');
end

function testSavedModelRetainsCalibration(testCase)
[model,data]=fit_fixture(2,2,0);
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
data=iddata(zeros(size(commands)),commands,.02);
modelData=struct('MotorOffCommandUs',0,'DeadzoneCommandUs',100,'ThrustMapNewton',shiftedMap);
regressors=AeropendulumPhysicsNlarx.regressors(data,2,0,modelData,1);
model=idnlarx(data.OutputName,data.InputName,regressors,idLinear,'Ts',data.Ts);
values=getreg(model,data,'z');values=values{:,:};
verifyGreaterThan(testCase,values(3,4),0);
verifyEqual(testCase,values(:,4),data.Ts^2*ppval(map,commands),'AbsTol',1e-12);
end
