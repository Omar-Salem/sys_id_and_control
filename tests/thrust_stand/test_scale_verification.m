function tests=test_scale_verification
tests=functiontests(localfunctions);
end
function testKnownWeightsPassAndAreSaved(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
io=fake_io(@(mass,~) mass);
r=ThrustStandScaleVerification.run([100;500],1,io,path);
verifyTrue(testCase,r.Passed);verifyEqual(testCase,r.VerifiedRangeGrams,[0 500]);
verifyEqual(testCase,height(r.Checks),4);
saved=load(path);verifyEqual(testCase,saved.scaleVerification,r);
end
function testStableButWrongGainFails(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
io=fake_io(@(mass,~) 1.1*mass);
verifyError(testCase,@() ThrustStandScaleVerification.run([100;500],1,io,path),'ThrustScale:VerificationFailed');
saved=load(path);verifyFalse(testCase,saved.scaleVerification.Passed);
verifyEqual(testCase,numel(saved.scaleVerification.Attempts),3);
end
function testScaleCanBeCorrectedBeforeRetry(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
io=fake_io(@(mass,attempt) mass*(1+.1*(attempt==1)));
r=ThrustStandScaleVerification.run([100;500],1,io,path);
verifyTrue(testCase,r.Passed);verifyEqual(testCase,numel(r.Attempts),2);
verifyFalse(testCase,r.Attempts{1}.Passed);
end
function testTooSmallReferenceMassesAreRejected(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
verifyError(testCase,@() ThrustStandScaleVerification.run([1;2],1,fake_io(@(m,~) m),path),'ThrustScale:ReferenceMasses');
end
function [path,cleanup]=checkpoint()
path=[tempname '.mat'];cleanup=onCleanup(@() remove(path));
end
function remove(path)
if isfile(path), delete(path); end
end
function io=fake_io(model)
current=0;attempt=0;clock=0;
io=struct('Tare',@tare,'PlaceMass',@place,'ReadReading',@read,'Wait',@wait,'Clock',@get_clock);
    function tare(), attempt=attempt+1; end
    function place(mass), current=mass; end
    function value=read(~), value=model(current,attempt); end
    function wait(seconds), clock=clock+seconds; end
    function value=get_clock(), value=clock; end
end
