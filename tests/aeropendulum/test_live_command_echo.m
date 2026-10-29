function tests = test_live_command_echo
tests = functiontests(localfunctions);
end

function testClampedCommandFailsInReceivedBatch(testCase)
requested = [1140;1140;1145;1145;1150];
returned = [1140;1140;1140;1140];
% Validate only newly received samples, against their original queue positions.
indices = 3:4;
verifyError(testCase,@() acquisition.RunValidator.validate_command_echo( ...
    returned(indices,:),requested(indices,:),'live sweep'), ...
    'SYSID:CommandEchoMismatch');
end

function testQueuedFutureCommandsDoNotCauseMismatch(testCase)
requested = [1135;1140;1145;1150];
returned = requested(1:2);
acquisition.RunValidator.validate_command_echo(returned,requested(1:2,:),'live sweep');
end

function testMultipleActuatorEchoes(testCase)
requested = [1000 20;1100 30];
acquisition.RunValidator.validate_command_echo(requested,requested,'two actuators');
returned = requested;
returned(2,2) = 25;
verifyError(testCase,@() acquisition.RunValidator.validate_command_echo( ...
    returned,requested,'two actuators'),'SYSID:CommandEchoMismatch');
end

function testEmptyReceivedBatch(testCase)
acquisition.RunValidator.validate_command_echo(zeros(0,1),zeros(0,1),'waiting');
end

function testEchoLengthMismatch(testCase)
verifyError(testCase,@() acquisition.RunValidator.validate_command_echo( ...
    [1140;1140],1140,'live sweep'),'SYSID:CommandEchoLengthMismatch');
end
