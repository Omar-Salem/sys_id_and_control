function tests=test_map_verification
tests=functiontests(localfunctions);
end
function testReferenceChangesUseCombinedBudgets(testCase)
check=ThrustStandCalibrationValidation.reference_check(20,1,21.5,1);
verifyTrue(testCase,check.Passed);
check=ThrustStandCalibrationValidation.reference_check(20,1,23,1);
verifyFalse(testCase,check.Passed);
end
function testIntermediateCommandsAreIndependentAndCoverPoweredRange(testCase)
c=calibration();
u=ThrustStandMapVerification.intermediate_commands(c);
verifyLessThanOrEqual(testCase,numel(u),5);
verifyFalse(testCase,any(ismember(u,c.CommandLevels)));
verifyGreaterThan(testCase,min(u),min(c.CommandLevels));
verifyLessThan(testCase,max(u),max(c.CommandLevels));
end
function testWrongInterpolantFailsAtIndependentCommands(testCase)
c=calibration();v=struct('CommandLevels',[1002;1007],'ThrustGrams',[2;7],'UncertaintyGrams',[.1;.1]);
correct=pchip(c.CommandLevels,c.ThrustGrams*9.80665e-3);
checks=ThrustStandMapVerification.prediction_checks(c,correct,v);
verifyTrue(testCase,all(checks.Passed));
wrong=pchip(c.CommandLevels,2*c.ThrustGrams*9.80665e-3);
checks=ThrustStandMapVerification.prediction_checks(c,wrong,v);
verifyFalse(testCase,any(checks.Passed));
end
function testCalibrationCommandsCannotValidateTheirOwnFit(testCase)
c=calibration();v=struct('CommandLevels',1005,'ThrustGrams',5,'UncertaintyGrams',.1);
fit=pchip(c.CommandLevels,c.ThrustGrams*9.80665e-3);
verifyError(testCase,@() ThrustStandMapVerification.prediction_checks(c,fit,v),'ThrustMap:NonIndependentCommands');
end
function testPeriodicReferencesRunDuringAcquisitionAndAtEnd(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,state]=fake_io(@(u,~) max(0,u-1000));
r=ThrustStandCalibrationAcquisition.run((1000:5:1020)',.1,io,path,struct(),ReferenceEveryLevels=2);
verifyTrue(testCase,r.Passed);
verifyEqual(testCase,numel(r.ReferenceChecks),2);
verifyTrue(testCase,all(cellfun(@(c) c.Passed,r.ReferenceChecks)));
verifyEqual(testCase,r.ReferenceCommandUs,1005);
verifyEqual(testCase,state(),1000);
end
function testReferenceDriftStopsBeforeFinishingSweep(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,state]=fake_io(@(u,v) max(0,u-1000)+2*double(u==1005 && v>=2));
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run((1000:5:1020)',.1,io,path,struct(),ReferenceEveryLevels=2), ...
    'ThrustMap:ReferenceDrift');
saved=load(path);verifyFalse(testCase,saved.acquisitionRecord.Passed);
verifyTrue(testCase,isnan(saved.acquisitionRecord.ThrustGrams(end)));
verifyFalse(testCase,saved.acquisitionRecord.ReferenceChecks{1}.Passed);
verifyEqual(testCase,state(),1000);
end
function testEndToEndIndependentVerificationIsSavedSeparately(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
c=calibration();fit=pchip(c.CommandLevels,c.ThrustGrams*9.80665e-3);
[io,state]=fake_io(@(u,~) max(0,u-1000));
r=ThrustStandMapVerification.run(c,fit,.1,io,path,struct());
verifyTrue(testCase,r.Passed);verifyTrue(testCase,all(r.Checks.Passed));
verifyEqual(testCase,numel(r.ReferenceChecks),2);
verifyEqual(testCase,state(),1000);
saved=load(path);verifyEqual(testCase,saved.verificationRecord,r);
verifyFalse(testCase,any(ismember(r.Acquisition.CommandLevels,c.CommandLevels)));
end
function testPredictionMismatchPreservesRejectedVerification(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
c=calibration();fit=pchip(c.CommandLevels,2*c.ThrustGrams*9.80665e-3);
[io,state]=fake_io(@(u,~) max(0,u-1000));
verifyError(testCase,@() ThrustStandMapVerification.run(c,fit,.1,io,path,struct()),'ThrustMap:PredictionValidationFailed');
saved=load(path);verifyFalse(testCase,saved.verificationRecord.Passed);
verifyFalse(testCase,all(saved.verificationRecord.Checks.Passed));
verifyEqual(testCase,state(),1000);
end
function c=calibration()
c=struct('CommandLevels',(1000:5:1020)','ThrustGrams',(0:5:20)', ...
 'UncertaintyGrams',.1*ones(5,1),'ReferenceCommandUs',1005, ...
 'ReferenceThrustGrams',5,'ReferenceUncertaintyGrams',.1,'MotorOffCommand',1000);
end
function [path,cleanup]=checkpoint()
path=[tempname '.mat'];cleanup=onCleanup(@() cleanup_files(path));
end
function cleanup_files(path)
[folder,name]=fileparts(path);
files=dir(fullfile(folder,[name '*.mat']));
for k=1:numel(files), delete(fullfile(files(k).folder,files(k).name)); end
end
function [io,state]=fake_io(model)
current=1000;clock=0;visits=zeros(3000,1);
io=struct('SetCommand',@set_command,'ReadReading',@read,'Wait',@wait, ...
 'Clock',@get_clock,'Tare',@() []);state=@get_state;
    function set_command(u)
        if u~=current && u~=1000, visits(u)=visits(u)+1; end
        current=u;
    end
    function value=read(prompt)
        if startsWith(prompt,'Motor off'), value=0; else, value=model(current,visits(current)); end
    end
    function wait(seconds), clock=clock+seconds; end
    function value=get_clock(), value=clock; end
    function value=get_state(), value=current; end
end
