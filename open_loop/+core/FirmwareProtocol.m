classdef FirmwareProtocol
    methods (Static)
        function protocol = build_firmware_protocol_contract(actuatorCfg)
        commandDataType = core.CommandDataType.canonical_command_data_type(actuatorCfg.dataType);
        commandByteCount = core.CommandDataType.command_data_type_byte_count(commandDataType);

        protocol = struct();
        protocol.protocolVersion = uint16(1);
        protocol.requestMagic = uint32(hex2dec('53595136'));
        protocol.responseMagic = uint32(hex2dec('53595236'));
        protocol.endianMarker = uint32(hex2dec('01020304'));
        protocol.schemaId = uint32(hex2dec('53594435'));
        protocol.requestHeaderByteCount = 20;
        protocol.responseHeaderByteCount = 20;
        protocol.commandDataType = commandDataType;
        protocol.commandByteCount = commandByteCount;
        protocol.sampleByteCount = 8 + commandByteCount;
        protocol.initialCommandPrimeCount = 128;
        protocol.commandChunkSampleCount = 128;
        protocol.resultReadByteCount = 4096;
        end
    end
end
