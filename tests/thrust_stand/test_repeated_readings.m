function tests=test_repeated_readings
tests=functiontests(localfunctions);
end
function testStableReadingsCarryResolutionUncertainty(testCase)
r=record([10;10.1;9.9]);
[ok,centre,uncertainty]=ThrustStandCalibrationAcquisition.assess_level(r,.1);
verifyTrue(testCase,ok);verifyEqual(testCase,centre,10,'AbsTol',1e-10);
verifyGreaterThanOrEqual(testCase,uncertainty,.1);
end
function testOneGramScaleUsesTwoGramSpreadFloor(testCase)
[ok,centre,uncertainty]=ThrustStandCalibrationAcquisition.assess_level(record([99;100;101]),1);
verifyTrue(testCase,ok);verifyEqual(testCase,centre,100);verifyEqual(testCase,uncertainty,1);
verifyFalse(testCase,ThrustStandCalibrationAcquisition.assess_level(record([98;100;102]),1));
end
function testRejectsUnsettledReadings(testCase)
[ok,~,~,reason]=ThrustStandCalibrationAcquisition.assess_level(record([10;12;14]),.1);
verifyFalse(testCase,ok);verifyTrue(testCase,contains(reason,'spread'));
end
function testSingleZeroSkipsRepeats(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,~]=fake_io(0);
result=ThrustStandCalibrationAcquisition.run(1000,1,io,path,struct());
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.Attempts{1}.ReadingsGrams,0);
verifyEqual(testCase,result.UncertaintyGrams,1);
end
function testRejectsUntimedReadings(testCase)
r=record([10;10;10]);r.ReadingTimesSeconds=[1;1.1;1.2];
verifyFalse(testCase,ThrustStandCalibrationAcquisition.assess_level(r,.1));
end
function testRetriesOnlyFailedLevelAndPersistsEveryAttempt(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
values=[0,10,12,14,10,10.1,9.9,20,20.1,19.9];
[io,readState]=fake_io(values);
result=ThrustStandCalibrationAcquisition.run([1000;1005;1010],.1,io,path,struct());
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.ThrustGrams,[0;10;20],'AbsTol',1e-10);
verifyEqual(testCase,numel(result.Attempts),4);
verifyFalse(testCase,result.Attempts{2}.Accepted);
state=readState();verifyEqual(testCase,state.Command,1000);
verifyEqual(testCase,state.TareCount,9);
saved=load(path);verifyEqual(testCase,saved.acquisitionRecord,result);
end
function testPersistentDropRejectsWithoutLosingReadings(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
values=[0,10,10,10,repmat([5,5,5],1,3)];
[io,readState]=fake_io(values);
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run([1000;1005;1010],.1,io,path,struct()), ...
    'ThrustMap:LevelRejected');
saved=load(path);verifyFalse(testCase,saved.acquisitionRecord.Passed);
verifyTrue(testCase,contains(saved.acquisitionRecord.Attempts{end}.Reason,'decreased'));
state=readState();verifyEqual(testCase,state.Command,1000);
end
function testCancellationStopsMotorAndPreservesPartialAttempt(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,readState]=fake_io([0,10]);
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run([1000;1005],.1,io,path,struct()),'Fixture:Cancelled');
state=readState();verifyEqual(testCase,state.Command,1000);
saved=load(path);verifyEqual(testCase,saved.acquisitionRecord.Attempts{end}.ReadingsGrams,10);
end
function testRepeatedPoweredPlateausDoNotInterruptAcquisition(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
thrust=[0;10;10;10;20;20;20;30];
values=[0 repelem(thrust(2:end)',3)];
[io,readState]=fake_io(values);
result=ThrustStandCalibrationAcquisition.run((1000:1007)',1,io,path,struct());
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.ThrustGrams,thrust);
check=ThrustStandCalibrationValidation.assess(result.CommandLevels,result.ThrustGrams, ...
 MeasurementResolutionGrams=1);
verifyTrue(testCase,check.Passed);
verifyEqual(testCase,height(check.PositivePlateaus),2);
state=readState();verifyEqual(testCase,state.Command,1000);
end

function r=record(values)
r=struct('ReadingsGrams',values,'ReadingTimesSeconds',(1:numel(values))'*2);
end
function [path,cleanup]=checkpoint()
path=[tempname '.mat'];cleanup=onCleanup(@() delete(path));
end
function [io,readState]=fake_io(values)
position=0;clock=0;current=1000;tareCount=0;
io=struct('SetCommand',@set_command,'ReadReading',@read,'Wait',@wait, ...
 'Clock',@get_clock,'Tare',@tare);
readState=@get_state;
    function tare()
        assert(current==1000,'Fixture:MotorRunning','Motor must be off before taring.');
        tareCount=tareCount+1;
    end
    function value=get_clock()
        value=clock;
    end
    function value=get_state()
        value=struct('Command',current,'TareCount',tareCount);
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
