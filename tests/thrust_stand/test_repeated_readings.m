function tests=test_repeated_readings
tests=functiontests(localfunctions);
end
function testStableReadingsCarryResolutionAndTareUncertainty(testCase)
r=record([10;10.1;9.9],.1,.1);
[ok,centre,uncertainty]=ThrustStandCalibrationAcquisition.assess_level(r,.1);
verifyTrue(testCase,ok);verifyEqual(testCase,centre,9.9,'AbsTol',1e-10);
verifyGreaterThanOrEqual(testCase,uncertainty,.1);
end
function testOneGramScaleUsesTwoGramSpreadFloor(testCase)
[ok,centre,uncertainty]=ThrustStandCalibrationAcquisition.assess_level(record([99;100;101],0,0),1);
verifyTrue(testCase,ok);verifyEqual(testCase,centre,100);verifyEqual(testCase,uncertainty,1);
verifyFalse(testCase,ThrustStandCalibrationAcquisition.assess_level(record([98;100;102],0,0),1));
end
function testRejectsUnsettledReadings(testCase)
[ok,~,~,reason]=ThrustStandCalibrationAcquisition.assess_level(record([10;12;14],0,0),.1);
verifyFalse(testCase,ok);verifyTrue(testCase,contains(reason,'spread'));
end
function testRejectsTareDrift(testCase)
[ok,~,~,reason]=ThrustStandCalibrationAcquisition.assess_level(record([10;10;10],0,.4),.1);
verifyFalse(testCase,ok);verifyTrue(testCase,contains(reason,'tare'));
end
function testRejectsUntimedReadings(testCase)
r=record([10;10;10],0,0);r.ReadingTimesSeconds=[1;1.1;1.2];
verifyFalse(testCase,ThrustStandCalibrationAcquisition.assess_level(r,.1));
end
function testRetriesOnlyFailedLevelAndPersistsEveryAttempt(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
values=[0, 0,0,0, 0, ... % motor-off level
 0, 10,12,14, 0, ... % unstable level
 0, 10,10.1,9.9, 0, ... % successful retry
 0, 20,20.1,19.9, 0];
[io,readState]=fake_io(values);
result=ThrustStandCalibrationAcquisition.run([1000;1005;1010],.1,io,path,struct());
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.ThrustGrams,[0;10;20],'AbsTol',1e-10);
verifyEqual(testCase,numel(result.Attempts),4);
verifyFalse(testCase,result.Attempts{2}.Accepted);
state=readState();verifyEqual(testCase,state.Command,1000);
saved=load(path);verifyEqual(testCase,saved.acquisitionRecord,result);
end
function testPersistentDropRejectsWithoutLosingReadings(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
values=[0,0,0,0,0, 0,10,10,10,0, repmat([0,5,5,5,0],1,3)];
[io,readState]=fake_io(values);
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run([1000;1005;1010],.1,io,path,struct()), ...
    'ThrustMap:LevelRejected');
saved=load(path);verifyFalse(testCase,saved.acquisitionRecord.Passed);
verifyTrue(testCase,contains(saved.acquisitionRecord.Attempts{end}.Reason,'decreased'));
state=readState();verifyEqual(testCase,state.Command,1000);
end
function testCancellationStopsMotorAndPreservesPartialAttempt(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,readState]=fake_io([0,0,0,0,0,0,10]);
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run([1000;1005],.1,io,path,struct()),'Fixture:Cancelled');
state=readState();verifyEqual(testCase,state.Command,1000);
saved=load(path);verifyEqual(testCase,saved.acquisitionRecord.Attempts{end}.ReadingsGrams,10);
end
function r=record(values,before,after)
r=struct('ReadingsGrams',values,'ReadingTimesSeconds',[2;4;6], ...
 'ZeroBeforeGrams',before,'ZeroAfterGrams',after);
end
function [path,cleanup]=checkpoint()
path=[tempname '.mat'];cleanup=onCleanup(@() delete(path));
end
function [io,readState]=fake_io(values)
position=0;clock=0;current=1000;
io=struct('SetCommand',@set_command,'ReadReading',@read,'Wait',@wait, ...
 'Clock',@get_clock,'Tare',@() []);
readState=@get_state;
    function value=get_clock()
        value=clock;
    end
    function value=get_state()
        value=struct('Command',current);
    end
    function set_command(value)
        current=value;
    end
    function value=read(~)
        position=position+1;
        if position>numel(values), error('Fixture:Cancelled','Simulated cancellation'); end
        value=values(position);
    end
    function wait(seconds)
        clock=clock+seconds;
    end
end
