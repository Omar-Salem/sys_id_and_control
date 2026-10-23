function tests = test_sanity_physics_gate
 tests = functiontests(localfunctions);
end

function testUnsafeMapRejectedBeforeAcquisition(testCase)
cfg = config.ProjectConfig.build_cfg(fullfile( ...
    fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
map = pchip([1000 1010 1200], [0 100 1000]);
verifyError(testCase, @() run(AeropendulumOutputSanityAnalysis( ...
    cfg, protocol, map, @unexpected_acquisition)), ...
    'AeropendulumStep:NoCommandWithinWorkEnergyBound');
end

function testDeadzoneUnsafeMapRejectedBeforeAcquisition(testCase)
cfg = config.ProjectConfig.build_cfg(fullfile( ...
    fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
map = pchip([1000 1010 1200], [0 100 1000]);
verifyError(testCase, @() run(AeropendulumDeadzoneDiscovery( ...
    cfg, protocol, map, @unexpected_acquisition)), ...
    'AeropendulumStep:NoCommandWithinWorkEnergyBound');
end

function rawRun = unexpected_acquisition(~, ~, ~, ~)
error('Test:UnexpectedAcquisition', 'No hardware acquisition should be attempted.');
rawRun = struct(); %#ok<UNRCH>
end
