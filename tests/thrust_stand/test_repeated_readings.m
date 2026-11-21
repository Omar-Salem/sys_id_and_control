function tests=test_repeated_readings
tests=functiontests(localfunctions);
end
function testSingleReadingCarriesResolutionUncertainty(testCase)
r=record(10);
[ok,centre,uncertainty]=ThrustStandCalibrationAcquisition.assess_level(r,.1);
verifyTrue(testCase,ok);verifyEqual(testCase,centre,10,'AbsTol',1e-10);
verifyGreaterThanOrEqual(testCase,uncertainty,.1);
end
function testOneGramScaleRetainsResolutionUncertainty(testCase)
[ok,centre,uncertainty]=ThrustStandCalibrationAcquisition.assess_level(record(100),1);
verifyTrue(testCase,ok);verifyEqual(testCase,centre,100);verifyEqual(testCase,uncertainty,1);
end
function testRejectsUnexpectedRepeatedReadings(testCase)
verifyError(testCase,@() ThrustStandCalibrationAcquisition.assess_level(record([10;12;14]),.1), ...
    'ThrustMap:IncompleteReadings');
end
function testSingleZeroSkipsRepeats(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,~]=fake_io(0);
result=ThrustStandCalibrationAcquisition.run(1000,1,io,path,struct('manualThrustMap',struct('settlingTimeSeconds',2)));
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.Attempts{1}.ReadingsGrams,0);
verifyEqual(testCase,result.UncertaintyGrams,1);
end
function testRejectsUntimedReadings(testCase)
r=record(10);r.ReadingTimesSeconds=[];
verifyFalse(testCase,ThrustStandCalibrationAcquisition.assess_level(r,.1));
end
function testFailedLevelStopsWithoutRetryAndPersistsReading(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
values=[0,-10,10,20];
[io,readState]=fake_io(values);
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run([1000;1005;1010],.1,io,path,struct('manualThrustMap',struct('settlingTimeSeconds',2))), ...
    'ThrustMap:LevelRejected');
saved=load(path);result=saved.acquisitionRecord;
verifyFalse(testCase,result.Passed);
verifyEqual(testCase,numel(result.Attempts),2);
verifyFalse(testCase,result.Attempts{2}.Accepted);
verifyEqual(testCase,result.Attempts{2}.ReadingsGrams,-10);
state=readState();verifyEqual(testCase,state.Command,1000);
verifyEqual(testCase,state.TareCount,0);
end
function testPersistentDropRejectsWithoutLosingReadings(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
values=[0,10,5];
[io,readState]=fake_io(values);
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run([1000;1005;1010],.1,io,path,struct('manualThrustMap',struct('settlingTimeSeconds',2))), ...
    'ThrustMap:LevelRejected');
saved=load(path);verifyFalse(testCase,saved.acquisitionRecord.Passed);
verifyTrue(testCase,contains(saved.acquisitionRecord.Attempts{end}.Reason,'command direction'));
state=readState();verifyEqual(testCase,state.Command,1000);
end
function testCancellationStopsMotorAndPreservesCompletedReadings(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,readState]=fake_io([0]);
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run([1000;1005],.1,io,path,struct('manualThrustMap',struct('settlingTimeSeconds',2))),'Fixture:Cancelled');
state=readState();verifyEqual(testCase,state.Command,1000);
saved=load(path);verifyFalse(testCase,saved.acquisitionRecord.Passed);
verifyEqual(testCase,saved.acquisitionRecord.ThrustGrams(1),0);
end
function testRepeatedPoweredPlateausDoNotInterruptAcquisition(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
thrust=[0;10;10;10;20;20;20;30];
values=thrust';
[io,readState]=fake_io(values);
result=ThrustStandCalibrationAcquisition.run((1000:1007)',1,io,path,struct('manualThrustMap',struct('settlingTimeSeconds',2)));
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.ThrustGrams,thrust);
check=ThrustStandCalibrationValidation.assess(result.CommandLevels,result.ThrustGrams, ...
 MeasurementResolutionGrams=1);
verifyTrue(testCase,check.Passed);
verifyEqual(testCase,height(check.PositivePlateaus),2);
state=readState();verifyEqual(testCase,state.Command,1000);
end

function testDescendingSweepPreservesOrder(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,readState]=fake_io([20,10,0]);
result=ThrustStandCalibrationAcquisition.run([1010;1005;1000],.1,io,path,struct('manualThrustMap',struct('settlingTimeSeconds',2)));
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.CommandLevels,[1010;1005;1000]);
verifyEqual(testCase,result.ThrustGrams,[20;10;0]);
state=readState();verifyEqual(testCase,state.Command,1000);
end
function testDescendingZeroSkipsLowerCommandsAndPersists(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,readState]=fake_io([8,0]);
commands=[1090;1080;1070;1060];
result=ThrustStandCalibrationAcquisition.run(commands,1,io,path, ...
    struct('manualThrustMap',struct('settlingTimeSeconds',2)));
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.CommandLevels,commands);
verifyEqual(testCase,result.ThrustGrams,[8;0;0;0]);
verifyEqual(testCase,result.UncertaintyGrams,ones(4,1));
verifyEqual(testCase,numel(result.Attempts),2);
state=readState();
verifyEqual(testCase,state.Commands,[1090;1080;1060;1060]);
verifyEqual(testCase,state.TimeSeconds,4);
saved=load(path);verifyEqual(testCase,saved.acquisitionRecord,result);
end
function testDescendingSweepRejectsIncreasingThrust(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,~]=fake_io([10,20]);
verifyError(testCase,@() ThrustStandCalibrationAcquisition.run([1010;1005;1000],.1,io,path,struct('manualThrustMap',struct('settlingTimeSeconds',2))), ...
    'ThrustMap:LevelRejected');
end

function testFivePoweredCyclesAndAggregation(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
values=[repmat([0,10,20,12],1,5),0];
[io,readState]=fake_io(values);
cfg=struct('manualThrustMap',struct('settlingTimeSeconds',3,'cycles',5));
result=ThrustStandCalibrationAcquisition.run_cycles([1000;1005;1010],1,io,path,cfg);
expected=[repmat([1000;1005;1010;1005],5,1);1000];
verifyEqual(testCase,result.SweepCommandLevels,expected);
verifyEqual(testCase,numel(result.Cycles),5);
verifyEqual(testCase,result.Cycles{5}.CommandLevels,[1000;1005;1010;1005;1000]);
verifyEqual(testCase,result.ThrustGrams,[0;11;20]);
verifyEqual(testCase,result.UncertaintyGrams,[1;2;1]);
verifyEqual(testCase,result.DirectionDifferenceGrams(2),-2);
verifyEqual(testCase,numel(result.ReferenceChecks),4);
state=readState();
verifyEqual(testCase,state.Commands,[expected;1000]);
verifyEqual(testCase,state.TimeSeconds,3*numel(expected));
verifyEqual(testCase,state.TareCount,0);
saved=load(path);verifyEqual(testCase,saved.acquisitionRecord,result);
end

function testCyclesContinueAfterDescendingZero(testCase)
[path,cleanup]=checkpoint(); %#ok<ASGLU>
[io,readState]=fake_io([0,0,10,20,30,20,10,0,0,10,20,30,20,10,0]);
cfg=struct('manualThrustMap',struct('settlingTimeSeconds',2,'cycles',2));
result=ThrustStandCalibrationAcquisition.run_cycles((1000:5:1020)',1,io,path,cfg);
verifyTrue(testCase,result.Passed);
verifyEqual(testCase,result.ThrustGrams,[0;0;10;20;30]);
verifyEqual(testCase,numel(result.Attempts),15);
verifyEqual(testCase,numel(result.Cycles),2);
state=readState();verifyEqual(testCase,state.Command,1000);
end

function r=record(values)
r=struct('ReadingsGrams',values,'ReadingTimesSeconds',(1:numel(values))'*2);
end
function [path,cleanup]=checkpoint()
path=[tempname '.mat'];cleanup=onCleanup(@() delete(path));
end
function [io,readState]=fake_io(values)
position=0;clock=0;current=1000;tareCount=0;commands=[];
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
        value=struct('Command',current,'TareCount',tareCount,'Commands',commands,'TimeSeconds',clock);
    end
    function set_command(value)
        current=value;
        commands(end+1,1)=value;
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
