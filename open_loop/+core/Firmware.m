classdef Firmware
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

        function rawRun = read_hardware_run(mcu, protocol, appliedCommand, runName)
        tcpClient = core.Firmware.open_mcu_tcp_client(mcu);

        try
            appliedCommand = appliedCommand(:);
            commandSampleCount = numel(appliedCommand);

            core.Firmware.write_versioned_request_header( ...
                tcpClient, ...
                protocol, ...
                commandSampleCount);

            initialCommandCount = min( ...
                double(protocol.initialCommandPrimeCount), ...
                commandSampleCount);
            core.Firmware.write_command_samples( ...
                tcpClient, ...
                appliedCommand(1:initialCommandCount), ...
                protocol);

            headerBytes = core.Firmware.read_exact_bytes( ...
                tcpClient, ...
                protocol.responseHeaderByteCount, ...
                runName, ...
                "versioned response header");
            resultSampleCount = core.Firmware.decode_result_sample_count( ...
                headerBytes, ...
                protocol, ...
                commandSampleCount, ...
                runName);

            payloadByteCount = resultSampleCount * protocol.sampleByteCount;
            payloadBytes = core.Firmware.read_streamed_payload_bytes( ...
                tcpClient, ...
                appliedCommand, ...
                initialCommandCount, ...
                payloadByteCount, ...
                protocol, ...
                mcu, ...
                runName);

            rawRun = core.Firmware.decode_result_samples( ...
                payloadBytes, ...
                resultSampleCount, ...
                protocol, ...
                runName);
        catch runError
            clear tcpClient
            rethrow(runError);
        end

        clear tcpClient
        end

        function endpointText = describe_mcu_endpoint(mcu)
        endpointText = strjoin(core.Firmware.build_mcu_endpoint_candidates(mcu), " -> ");
        end
    end

    methods (Static, Access = private)
        function tcpClient = open_mcu_tcp_client(mcu)
        endpoints = core.Firmware.build_mcu_endpoint_candidates(mcu);
        port = double(mcu.port);
        timeoutSeconds = double(mcu.timeoutSeconds);
        lastConnectionError = [];

        for endpointIndex = 1:numel(endpoints)
            endpoint = endpoints(endpointIndex);

            try
                tcpClient = tcpclient( ...
                    char(endpoint), ...
                    port, ...
                    "Timeout", ...
                    timeoutSeconds);

                if endpointIndex > 1
                    fprintf("Connected to MCU endpoint fallback %s:%d\n", ...
                        endpoint, ...
                        port);
                end

                return
            catch connectionError
                lastConnectionError = connectionError;

                if endpointIndex < numel(endpoints)
                    fprintf("MCU endpoint %s:%d unavailable; trying fallback.\n", ...
                        endpoint, ...
                        port);
                end
            end
        end

        error("SYSID:McuConnectionFailed", ...
            "Could not connect to MCU endpoint(s) %s:%d. Last error: %s", ...
            core.Firmware.describe_mcu_endpoint(mcu), ...
            port, ...
            lastConnectionError.message);
        end

        function endpoints = build_mcu_endpoint_candidates(mcu)
        endpoints = strings(0, 1);

        if core.Firmware.struct_has_member(mcu, "host")
            endpoints = core.Firmware.append_nonempty_unique_endpoint(endpoints, mcu.host);
        end

        if core.Firmware.struct_has_member(mcu, "hostname")
            endpoints = core.Firmware.append_nonempty_unique_endpoint(endpoints, mcu.hostname);
        end

        if core.Firmware.struct_has_member(mcu, "ip")
            endpoints = core.Firmware.append_nonempty_unique_endpoint(endpoints, mcu.ip);
        end

        if isempty(endpoints)
            error("SYSID:MissingMcuEndpoint", ...
                "MCU config must define mcu.host, mcu.hostname, or mcu.ip.");
        end
        end

        function endpoints = append_nonempty_unique_endpoint(endpoints, value)
        endpoint = string(value);
        endpoint = strtrim(endpoint);

        if strlength(endpoint) == 0 || any(endpoint == endpoints)
            return
        end

        endpoints(end + 1, 1) = endpoint;
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end

        function write_command_samples(tcpClient, commandSamples, protocol)
        if isempty(commandSamples)
            return
        end

        write(tcpClient, commandSamples(:), char(protocol.commandDataType));
        end

        function payloadBytes = read_streamed_payload_bytes( ...
            tcpClient, appliedCommand, sentCommandCount, payloadByteCount, ...
            protocol, mcu, runName)
        payloadBytes = zeros(payloadByteCount, 1, "uint8");
        receivedByteCount = 0;
        commandSampleCount = numel(appliedCommand);
        lastProgressTimer = tic;

        while receivedByteCount < payloadByteCount || sentCommandCount < commandSampleCount
            previousSentCommandCount = sentCommandCount;
            previousReceivedByteCount = receivedByteCount;

            if sentCommandCount < commandSampleCount
                nextCommandCount = min( ...
                    double(protocol.commandChunkSampleCount), ...
                    commandSampleCount - sentCommandCount);
                commandIndex = (sentCommandCount + 1):(sentCommandCount + nextCommandCount);
                core.Firmware.write_command_samples( ...
                    tcpClient, ...
                    appliedCommand(commandIndex), ...
                    protocol);
                sentCommandCount = sentCommandCount + nextCommandCount;
            end

            availableByteCount = tcpClient.NumBytesAvailable;
            if availableByteCount > 0 && receivedByteCount < payloadByteCount
                readByteCount = min([ ...
                    availableByteCount, ...
                    payloadByteCount - receivedByteCount, ...
                    double(protocol.resultReadByteCount)]);
                receivedBytes = read(tcpClient, readByteCount, "uint8");
                receivedBytes = uint8(receivedBytes(:));
                nextReceivedByteCount = receivedByteCount + numel(receivedBytes);
                payloadBytes((receivedByteCount + 1):nextReceivedByteCount) = receivedBytes;
                receivedByteCount = nextReceivedByteCount;
            end

            if sentCommandCount ~= previousSentCommandCount || ...
                    receivedByteCount ~= previousReceivedByteCount
                lastProgressTimer = tic;
            elseif toc(lastProgressTimer) > double(mcu.timeoutSeconds)
                error("SYSID:TcpStreamingTimeout", ...
                    "Run '%s' made no streaming progress for %.2f s after sending %.0f/%.0f commands and receiving %.0f/%.0f payload bytes.", ...
                    runName, ...
                    mcu.timeoutSeconds, ...
                    sentCommandCount, ...
                    commandSampleCount, ...
                    receivedByteCount, ...
                    payloadByteCount);
            else
                pause(0.001);
            end
        end
        end

        function write_versioned_request_header(tcpClient, protocol, commandSampleCount)
        core.Firmware.write_uint32_le(tcpClient, protocol.requestMagic);
        core.Firmware.write_uint16_le(tcpClient, protocol.protocolVersion);
        core.Firmware.write_uint16_le(tcpClient, uint16(protocol.commandByteCount));
        core.Firmware.write_uint32_le(tcpClient, uint32(commandSampleCount));
        core.Firmware.write_uint32_le(tcpClient, protocol.endianMarker);
        core.Firmware.write_uint32_le(tcpClient, protocol.schemaId);
        end

        function resultSampleCount = decode_result_sample_count( ...
            headerBytes, protocol, expectedSampleCount, runName)
        headerBytes = uint8(headerBytes(:).');
        if numel(headerBytes) ~= protocol.responseHeaderByteCount
            error("SYSID:BadResponseHeaderSize", ...
                "Run '%s' response header has %.0f bytes, expected %.0f.", ...
                runName, ...
                numel(headerBytes), ...
                protocol.responseHeaderByteCount);
        end

        responseMagic = typecast(headerBytes(1:4), 'uint32');
        protocolVersion = typecast(headerBytes(5:6), 'uint16');
        sampleSizeBytes = double(typecast(headerBytes(7:8), 'uint16'));
        resultSampleCount = double(typecast(headerBytes(9:12), 'uint32'));
        endianMarker = typecast(headerBytes(13:16), 'uint32');
        schemaId = typecast(headerBytes(17:20), 'uint32');

        if responseMagic ~= protocol.responseMagic
            error("SYSID:BadResponseMagic", ...
                "Run '%s' bad response magic 0x%08X, expected 0x%08X.", ...
                runName, ...
                responseMagic, ...
                protocol.responseMagic);
        end

        if protocolVersion ~= protocol.protocolVersion
            error("SYSID:BadProtocolVersion", ...
                "Run '%s' firmware protocol version %.0f, expected %.0f.", ...
                runName, ...
                protocolVersion, ...
                protocol.protocolVersion);
        end

        if sampleSizeBytes ~= protocol.sampleByteCount
            error("SYSID:BadSampleSize", ...
                "Run '%s' firmware sampleSizeBytes=%.0f, MATLAB expects %.0f.", ...
                runName, ...
                sampleSizeBytes, ...
                protocol.sampleByteCount);
        end

        if resultSampleCount ~= expectedSampleCount
            error("SYSID:ResultCountMismatch", ...
                "Run '%s' firmware returned %.0f samples, expected %.0f.", ...
                runName, ...
                resultSampleCount, ...
                expectedSampleCount);
        end

        if endianMarker ~= protocol.endianMarker
            error("SYSID:BadEndianMarker", ...
                "Run '%s' bad endian marker 0x%08X, expected 0x%08X.", ...
                runName, ...
                endianMarker, ...
                protocol.endianMarker);
        end

        if schemaId ~= protocol.schemaId
            error("SYSID:BadSchemaId", ...
                "Run '%s' bad schemaId 0x%08X, expected 0x%08X.", ...
                runName, ...
                schemaId, ...
                protocol.schemaId);
        end
        end

        function write_uint32_le(tcpClient, value)
        bytes = typecast(uint32(value), "uint8");
        write(tcpClient, bytes, "uint8");
        end

        function write_uint16_le(tcpClient, value)
        bytes = typecast(uint16(value), "uint8");
        write(tcpClient, bytes, "uint8");
        end

        function bytes = read_exact_bytes(tcpClient, byteCount, runName, payloadName)
        bytes = zeros(byteCount, 1, "uint8");
        readCount = 0;
        lastProgressTimer = tic;
        timeoutSeconds = tcpClient.Timeout;

        while readCount < byteCount
            availableByteCount = tcpClient.NumBytesAvailable;

            if availableByteCount <= 0
                if toc(lastProgressTimer) > timeoutSeconds
                    error("SYSID:TcpReadTimeout", ...
                        "Run '%s' received %.0f/%.0f bytes for %s before %.2f s timeout.", ...
                        runName, ...
                        readCount, ...
                        byteCount, ...
                        payloadName, ...
                        timeoutSeconds);
                end

                pause(0.001);
                continue
            end

            readByteCount = min(availableByteCount, byteCount - readCount);
            receivedBytes = read(tcpClient, readByteCount, "uint8");
            receivedBytes = uint8(receivedBytes(:));
            nextReadCount = readCount + numel(receivedBytes);
            bytes((readCount + 1):nextReadCount) = receivedBytes;
            readCount = nextReadCount;
            lastProgressTimer = tic;
        end
        end

        function rawRun = decode_result_samples(payloadBytes, resultCount, protocol, runName)
        if numel(payloadBytes) ~= resultCount * protocol.sampleByteCount
            error("SYSID:PayloadByteCountMismatch", ...
                "Run '%s' payload byte count does not match the result count.", ...
                runName);
        end

        sampleBytes = reshape(uint8(payloadBytes(:)), protocol.sampleByteCount, resultCount);
        commandFirstByte = 5;
        commandLastByte = commandFirstByte + protocol.commandByteCount - 1;
        yFirstByte = commandLastByte + 1;

        rawRun = struct();
        rawRun.t = typecast(reshape(sampleBytes(1:4, :), [], 1), 'uint32');
        rawRun.t = rawRun.t(:);
        rawRun.u = core.Firmware.decode_command_echo_samples( ...
            sampleBytes(commandFirstByte:commandLastByte, :), ...
            protocol.commandDataType);
        rawRun.y = double(typecast(reshape(sampleBytes(yFirstByte:(yFirstByte + 3), :), [], 1), 'single'));
        rawRun.y = rawRun.y(:);
        end

        function commandSamples = decode_command_echo_samples(commandBytes, commandDataType)
        commandDataType = string(commandDataType);

        if commandDataType == "uint8"
            commandSamples = uint8(commandBytes(1, :).');
            return
        end

        if commandDataType == "int8"
            commandSamples = typecast(reshape(commandBytes, [], 1), 'int8');
            commandSamples = commandSamples(:);
            return
        end

        commandSamples = typecast(reshape(commandBytes, [], 1), char(commandDataType));
        commandSamples = commandSamples(:);
        end
    end
end
