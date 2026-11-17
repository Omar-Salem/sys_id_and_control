function tests = test_firmware_handshake
tests = functiontests(localfunctions);
end

function testMatchingCompiledContract(testCase)
[cfg, protocol, header, contract] = fixture();
verifyEqual(testCase, acquisition.FirmwareProtocol.validate_handshake_header( ...
    header, protocol, cfg.mcu), numel(contract));
acquisition.FirmwareProtocol.validate_handshake_contract(contract, protocol, cfg.mcu);
end

function testStale100HzFirmwareRejected(testCase)
[cfg, protocol, header] = fixture();
header(13:16) = typecast(uint32(10000), 'uint8');
verifyError(testCase, @() acquisition.FirmwareProtocol.validate_handshake_header( ...
    header, protocol, cfg.mcu), 'SYSID:FirmwareSamplePeriodMismatch');
end

function testProtocolAndEndianMismatchRejected(testCase)
[cfg, protocol, header] = fixture();
for index = [1, 5, 17]
    badHeader = header;
    badHeader(index) = badHeader(index) + 1;
    verifyError(testCase, @() acquisition.FirmwareProtocol.validate_handshake_header( ...
        badHeader, protocol, cfg.mcu), 'SYSID:FirmwareHandshakeMismatch');
end
end

function testWireSizesAndContractLengthRejected(testCase)
[cfg, protocol, header] = fixture();
for index = [7, 9, 11]
    badHeader = header;
    badHeader(index) = badHeader(index) + 1;
    verifyError(testCase, @() acquisition.FirmwareProtocol.validate_handshake_header( ...
        badHeader, protocol, cfg.mcu), 'SYSID:FirmwareChannelMismatch');
end
end

function testWrongPlantAndChannelOrderRejected(testCase)
[cfg, protocol, ~, contract] = fixture();
wrongPlant = cfg.mcu;
wrongPlant.plantIdentity = "aeropendulum";
verifyError(testCase, @() acquisition.FirmwareProtocol.validate_handshake_contract( ...
    contract, protocol, wrongPlant), 'SYSID:FirmwareChannelMismatch');
reordered = acquisition.FirmwareProtocol.build_contract(cfg.actuators, flipud(cfg.outputs));
verifyError(testCase, @() acquisition.FirmwareProtocol.validate_handshake_contract( ...
    contract, reordered, cfg.mcu), 'SYSID:FirmwareChannelMismatch');
end

function [cfg, protocol, header, contract] = fixture()
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'dc_motor', 'config.json'));
protocol = acquisition.FirmwareProtocol.build_contract(cfg.actuators, cfg.outputs);
contract = unicode2native(char(string(cfg.mcu.plantIdentity) + "|" + protocol.channelContract), 'UTF-8');
header = [typecast(uint32(protocol.responseMagic), 'uint8'), ...
    typecast(uint16(protocol.protocolVersion), 'uint8'), ...
    typecast(uint16(protocol.commandByteCount), 'uint8'), ...
    typecast(uint16(protocol.sampleByteCount), 'uint8'), ...
    typecast(uint16(numel(contract)), 'uint8'), ...
    typecast(uint32(floor(1e6 / cfg.mcu.sampleRateHz)), 'uint8'), ...
    typecast(uint32(protocol.endianMarker), 'uint8')];
end
