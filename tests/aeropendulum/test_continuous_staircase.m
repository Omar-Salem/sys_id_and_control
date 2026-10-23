function tests = test_continuous_staircase
 tests = functiontests(localfunctions);
end

function testFlatResponseAdvancesEarlyWithoutReset(testCase)
[cfg, protocol, map] = fixture();
controller = AeropendulumStaircaseController(cfg, protocol, map, "Sanity");
run = append(struct('t', [], 'u', [], 'y', []), 1000, 1.6, 100);
controller.observe(run);
verifyEqual(testCase, controller.DesiredCommand, 1010);
run = append(run, 1010, 1.6, 39);
controller.observe(run);
verifyEqual(testCase, controller.DesiredCommand, 1010);
run = append(run, 1010, 1.6, 1);
controller.observe(run);
verifyEqual(testCase, controller.DesiredCommand, 1020);
controller.observe(run);
verifyEqual(testCase, controller.DesiredCommand, 1020);
state = controller.result();
verifyEqual(testCase, state.PlateauDurationsSeconds, .4, 'AbsTol', 1e-12);
verifyFalse(testCase, controller.Stopped);
end

function testMovingResponseWaitsForSettling(testCase)
[cfg, protocol, map] = fixture();
controller = AeropendulumStaircaseController(cfg, protocol, map, "Sanity");
run = append(struct('t', [], 'u', [], 'y', []), 1000, 1.6, 100);
controller.observe(run);
run = append(run, 1010, linspace(1.6, 1.58, 40).', 40);
controller.observe(run);
verifyEqual(testCase, controller.DesiredCommand, 1010);
run = append(run, 1010, 1.58, 40);
controller.observe(run);
verifyEqual(testCase, controller.DesiredCommand, 1020);
end

function testOscillationIsNotMistakenForNoResponse(testCase)
[cfg, protocol, map] = fixture();
controller = AeropendulumStaircaseController(cfg, protocol, map, "Sanity");
run = append(struct('t', [], 'u', [], 'y', []), 1000, 1.6, 100);
controller.observe(run);
pitch = 1.6 + .02 * sin(2*pi*(0:39).'/20);
run = append(run, 1010, pitch, 40);
controller.observe(run);
verifyFalse(testCase, controller.Stopped);
verifyEqual(testCase, controller.DesiredCommand, 1010);
end

function testBreakawayConfirmedAtSameCommand(testCase)
[cfg, protocol, map] = fixture();
controller = AeropendulumStaircaseController(cfg, protocol, map, "Deadzone");
run = append(struct('t', [], 'u', [], 'y', []), 1000, 1.6, 100);
controller.observe(run);
run = append(run, 1010, 1.58, 40);
controller.observe(run);
verifyFalse(testCase, controller.Stopped);
controller.observe(run);
verifyFalse(testCase, controller.Stopped);
run = append(run, 1010, 1.58, 20);
controller.observe(run);
state = controller.result();
verifyTrue(testCase, state.BreakawayConfirmed);
verifyEqual(testCase, state.BreakawayCommandUs, 1010);
verifyEqual(testCase, controller.DesiredCommand, 1000);
end

function testDwellStartsAtEchoNotRequestedCommand(testCase)
[cfg, protocol, map] = fixture();
controller = AeropendulumStaircaseController(cfg, protocol, map, "Sanity");
run = append(struct('t', [], 'u', [], 'y', []), 1000, 1.6, 100);
controller.observe(run);
run = append(run, 1000, 1.6, 80);
controller.observe(run);
verifyEqual(testCase, controller.DesiredCommand, 1010);
run = append(run, 1010, 1.6, 39);
controller.observe(run);
verifyEqual(testCase, controller.DesiredCommand, 1010);
end

function testFirstCommandRespectsQueueEnergyAllowance(testCase)
[cfg, protocol, ~] = fixture();
cfg.staircase.stopLatencyAllowanceSeconds = 10;
map = pchip([1000 1010 1200], [0 .1 .1]);
controller = AeropendulumStaircaseController(cfg, protocol, map, "Sanity");
run = append(struct('t', [], 'u', [], 'y', []), 1000, 1.6, 100);
controller.observe(run);
verifyTrue(testCase, controller.Stopped);
verifyEqual(testCase, controller.StopReason, "EnergyLimit");
verifyEqual(testCase, controller.DesiredCommand, 1000);
end

function testInterruptedEchoCannotConfirmBreakaway(testCase)
[cfg, protocol, map] = fixture();
controller = AeropendulumStaircaseController(cfg, protocol, map, "Deadzone");
run = append(struct('t', [], 'u', [], 'y', []), 1000, 1.6, 100);
controller.observe(run);
run = append(run, 1010, 1.58, 40);
controller.observe(run);
run = append(run, 1000, 1.58, 20);
controller.observe(run);
state = controller.result();
verifyTrue(testCase, controller.Stopped);
verifyEqual(testCase, controller.StopReason, "CommandEchoMismatch");
verifyFalse(testCase, state.BreakawayConfirmed);
end

function testExactlyFortyFiveDegreesStopsImmediately(testCase)
[cfg, protocol, map] = fixture();
controller = AeropendulumStaircaseController(cfg, protocol, map, "Sanity");
run = append(struct('t', [], 'u', [], 'y', []), 1000, pi/2, 100);
controller.observe(run);
run = append(run, 1010, pi/4, 1);
controller.observe(run);
verifyTrue(testCase, controller.Stopped);
verifyEqual(testCase, controller.StopReason, "TargetReached");
verifyEqual(testCase, controller.DesiredCommand, 1000);
end

function testWrongDirectionCutoffDoesNotPassSanity(testCase)
[cfg, protocol, map] = fixture();
controller = AeropendulumStaircaseController(cfg, protocol, map, "Sanity");
run = append(struct('t', [], 'u', [], 'y', []), 1000, pi/2, 100);
controller.observe(run);
run = append(run, 1010, 3*pi/4, 1);
controller.observe(run);
verifyTrue(testCase, controller.Stopped);
verifyEqual(testCase, controller.StopReason, "ExcursionLimit");
verifyEqual(testCase, controller.DesiredCommand, 1000);
end

function testCumulativeOscillatoryWorkStopsRun(testCase)
[cfg, protocol, ~] = fixture();
map = pchip([1000 1010 1200], [0 .1 .1]);
controller = AeropendulumStaircaseController(cfg, protocol, map, "Sanity");
run = append(struct('t', [], 'u', [], 'y', []), 1000, 1.6, 100);
controller.observe(run);
run = append(run, 1010, 1.6 + .04 * repmat([-1; 1], 50, 1), 100);
controller.observe(run);
verifyTrue(testCase, controller.Stopped);
verifyEqual(testCase, controller.StopReason, "EnergyLimit");
verifyEqual(testCase, controller.DesiredCommand, 1000);
end

function testOneContinuousCaptureHasOnlyFinalMotorOff(testCase)
[cfg, protocol, map] = fixture();
acquirer = AeropendulumStaircaseAcquisition(cfg, protocol, map, @flat_stream);
result = acquirer.run("Sanity");
u = double(result.RawRun.u(:));
first = find(u > 1000, 1);
last = find(u > 1000, 1, 'last');
verifyGreaterThan(testCase, last, first);
verifyGreaterThanOrEqual(testCase, diff(u(first:last)), zeros(last-first, 1));
verifyEqual(testCase, u(last+1:end), 1000 * ones(numel(u)-last, 1));
verifyEqual(testCase, result.StopReason, "CommandCeiling");
verifyLessThanOrEqual(testCase, max(result.PlateauDurationsSeconds), .5);
end

function run = flat_stream(~, protocol, initial, maximum, lead, command, stop, recovery, ~)
prime = max([lead, protocol.initialCommandPrimeCount, protocol.preResponseCommandSampleCount]);
queue = repmat(initial, prime, 1);
run = struct('t', [], 'u', [], 'y', []);
requested = queue;
recovering = false;
while numel(run.t) < maximum
    count = min(lead, numel(queue));
    if count > 0
        values = queue(1:count);
        queue(1:count) = [];
        for index = 1:count
            run = append(run, values(index), 1.6, 1);
        end
    end
    if ~recovering && stop(run)
        tail = recovery(run);
        queue = [queue; tail]; %#ok<AGROW>
        requested = [requested; tail]; %#ok<AGROW>
        recovering = true;
    end
    if recovering
        if isempty(queue)
            break
        end
    else
        count = min(lead - numel(queue), maximum - numel(requested));
        values = zeros(count, 1);
        for index = 1:count
            values(index) = command(run);
        end
        queue = [queue; values]; %#ok<AGROW>
        requested = [requested; values]; %#ok<AGROW>
    end
end
run.requestedInput = requested;
end

function run = append(run, command, pitch, count)
start = numel(run.t);
run.t = [run.t; (start:start+count-1).' * 1e4];
run.u = [run.u; repmat(command, count, 1)];
if isscalar(pitch)
    pitch = repmat(pitch, count, 1);
end
run.y = [run.y; [pitch pitch]];
end

function [cfg, protocol, map] = fixture()
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.mcu.sampleRateHz = 100;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
protocol.initialCommandPrimeCount = 1;
protocol.preResponseCommandSampleCount = 1;
map = pchip([1000 1010 1200], [0 .0001 .003]);
end
