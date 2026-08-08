classdef core
    methods (Static)
        function cfg = build_cfg()
        projectConfig = core.load_project_config();
        cfg = struct();
        cfg.mcu = projectConfig.mcu;
        cfg.actuator = projectConfig.actuator;
        cfg.output = projectConfig.output;
        cfg.repeatability = projectConfig.repeatability;
        cfg.closedLoopMCUProject = projectConfig.closedLoopMCUProject;
        end

        function dataPath = build_project_data_path()
        dataPath = fullfile(fileparts(mfilename('fullpath')), "data.mat");
        end

        function protocol = build_firmware_protocol_contract(actuatorCfg)
        commandDataType = core.canonical_command_data_type(actuatorCfg.dataType);
        commandByteCount = core.command_data_type_byte_count(commandDataType);

        protocol = struct();
        protocol.protocolVersion = uint16(197);
        protocol.requestMagic = uint32(hex2dec('53595136'));
        protocol.responseMagic = uint32(hex2dec('53595236'));
        protocol.endianMarker = uint32(hex2dec('01020304'));
        protocol.schemaId = uint32(hex2dec('53594434'));
        protocol.requestHeaderByteCount = 20;
        protocol.responseHeaderByteCount = 20;
        protocol.commandDataType = commandDataType;
        protocol.commandByteCount = commandByteCount;
        protocol.sampleByteCount = 12 + commandByteCount;
        protocol.initialCommandPrimeCount = 128;
        protocol.commandChunkSampleCount = 128;
        protocol.resultReadByteCount = 4096;
        end

        function rawRun = acquire_raw_run(cfg, protocol, appliedCommand, runName)
        rawRun = core.read_hardware_run(cfg.mcu, protocol, appliedCommand, runName);
        core.validate_acquisition( ...
            rawRun, ...
            appliedCommand, ...
            cfg.mcu.sampleRateHz, ...
            runName);
        rawRun.acquisitionAttemptCount = 1;
        end

        function rawRun = acquire_validated_run(cfg, protocol, appliedCommand, runName)
        outputSpikeAcceptanceMargin = 0.10;
        maximumAttemptCount = 3;

        for attemptIndex = 1:maximumAttemptCount
            rawRun = core.acquire_raw_run( ...
                cfg, ...
                protocol, ...
                appliedCommand, ...
                runName);

            try
                core.validate_output_sanity( ...
                    rawRun, ...
                    runName, ...
                    outputSpikeAcceptanceMargin);
                rawRun.acquisitionAttemptCount = attemptIndex;
                return
            catch outputSanityException
                if ~core.is_output_sanity_exception(outputSanityException)
                    rethrow(outputSanityException);
                end

                if attemptIndex >= maximumAttemptCount
                    error("SYSID:OutputSanityRetriesExhausted", ...
                        "Run '%s' failed output sanity on all %.0f acquisition attempts. Last failure: %s", ...
                        runName, ...
                        maximumAttemptCount, ...
                        outputSanityException.message);
                end

                fprintf( ...
                    "  Run '%s' failed output sanity on acquisition attempt %.0f/%.0f; reacquiring. Last failure: %s\n", ...
                    runName, ...
                    attemptIndex, ...
                    maximumAttemptCount, ...
                    outputSanityException.message);
            end
        end

        error("SYSID:AcquisitionLoopExited", ...
            "Run '%s' acquisition exited before returning a validated run.", ...
            runName);
        end

        function tSeconds = elapsed_time_seconds(tRaw)
        tRaw = double(tRaw(:));
        if isempty(tRaw)
            error("SYSID:EmptyTimestampVector", ...
                "Hardware run returned no timestamp samples.");
        end

        tSeconds = (tRaw - tRaw(1)) * 1e-6;
        end

        function commandSpan = calculate_actuator_command_span(actuatorCfg)
        commandSpan = actuatorCfg.upperLimit - actuatorCfg.lowerLimit;
        end

        function commandValues = cast_actuator_command_values(actuatorCfg, commandValues)
        commandDataType = core.canonical_command_data_type(actuatorCfg.dataType);
        commandValues = double(commandValues(:));

        if any(~isfinite(commandValues))
            error("SYSID:InvalidCommandValue", ...
                "Command values must be finite before casting to the firmware command data type.");
        end

        switch commandDataType
            case "uint8"
                commandValues = core.cast_integer_command_values(commandValues, 0, double(intmax('uint8')), "uint8");
            case "uint16"
                commandValues = core.cast_integer_command_values(commandValues, 0, double(intmax('uint16')), "uint16");
            case "uint32"
                commandValues = core.cast_integer_command_values(commandValues, 0, double(intmax('uint32')), "uint32");
            case "int8"
                commandValues = core.cast_integer_command_values(commandValues, double(intmin('int8')), double(intmax('int8')), "int8");
            case "int16"
                commandValues = core.cast_integer_command_values(commandValues, double(intmin('int16')), double(intmax('int16')), "int16");
            case "int32"
                commandValues = core.cast_integer_command_values(commandValues, double(intmin('int32')), double(intmax('int32')), "int32");
            case "single"
                commandValues = single(commandValues);
            case "double"
                commandValues = double(commandValues);
        end
        end

        function validate_finite_vector(values, fieldName, runName)
        if all(isfinite(double(values)))
            return
        end

        error("SYSID:NonFiniteRunValues", ...
            "Run '%s' field '%s' contains NaN or Inf.", ...
            runName, ...
            fieldName);
        end

        function validate_output_sanity(rawRun, runName, acceptanceMargin)
        y = rawRun.y(:);
        core.validate_finite_vector(y, "y", runName);
        core.validate_no_gross_isolated_spikes(y, "y", runName);
        core.validate_no_robust_isolated_output_spikes( ...
            y, ...
            runName, ...
            acceptanceMargin);
        end

        function ratio = calculate_safe_ratio(numerator, denominator)
        ratio = nan(size(numerator));
        validMask = isfinite(numerator) & isfinite(denominator) & denominator ~= 0;
        ratio(validMask) = numerator(validMask) ./ denominator(validMask);
        end

        function endpointText = describe_mcu_endpoint(mcu)
        endpointText = strjoin(core.build_mcu_endpoint_candidates(mcu), " -> ");
        end
    end

    methods (Static, Access = private)
        function projectConfig = load_project_config()
        configPath = fullfile(fileparts(mfilename('fullpath')), "config.json");
        if ~isfile(configPath)
            error("SYSID:MissingConfigFile", ...
                "SysID config file not found: %s.", ...
                configPath);
        end

        projectConfig = jsondecode(fileread(configPath));
        end

        function commandDataType = canonical_command_data_type(commandDataType)
        commandDataType = lower(string(commandDataType));

        switch commandDataType
            case {"uint8", "uint16", "uint32", "int8", "int16", "int32", "single", "double"}
                return
            case {"float", "float32"}
                commandDataType = "single";
                return
        end

        error("SYSID:UnsupportedCommandDataType", ...
            "Unsupported command data type '%s'.", ...
            commandDataType);
        end

        function byteCount = command_data_type_byte_count(commandDataType)
        switch string(commandDataType)
            case {"uint8", "int8"}
                byteCount = 1;
            case {"uint16", "int16"}
                byteCount = 2;
            case {"uint32", "int32", "single"}
                byteCount = 4;
            case "double"
                byteCount = 8;
        end
        end

        function commandValues = cast_integer_command_values( ...
            commandValues, lowerLimit, upperLimit, commandDataType)
        commandValues = round(commandValues);

        if any(commandValues < lowerLimit) || any(commandValues > upperLimit)
            error("SYSID:CommandValueOutsideWireType", ...
                "Command values %.2f -> %.2f cannot be represented as %s.", ...
                min(commandValues), ...
                max(commandValues), ...
                commandDataType);
        end

        switch commandDataType
            case "uint8"
                commandValues = uint8(commandValues);
            case "uint16"
                commandValues = uint16(commandValues);
            case "uint32"
                commandValues = uint32(commandValues);
            case "int8"
                commandValues = int8(commandValues);
            case "int16"
                commandValues = int16(commandValues);
            case "int32"
                commandValues = int32(commandValues);
        end
        end

        function rawRun = read_hardware_run(mcu, protocol, appliedCommand, runName)
        tcpClient = core.open_mcu_tcp_client(mcu);

        try
            appliedCommand = appliedCommand(:);
            commandSampleCount = numel(appliedCommand);

            core.write_versioned_request_header( ...
                tcpClient, ...
                protocol, ...
                commandSampleCount);

            initialCommandCount = min( ...
                double(protocol.initialCommandPrimeCount), ...
                commandSampleCount);
            core.write_command_samples( ...
                tcpClient, ...
                appliedCommand(1:initialCommandCount), ...
                protocol);

            headerBytes = core.read_exact_bytes( ...
                tcpClient, ...
                protocol.responseHeaderByteCount, ...
                runName, ...
                "versioned response header");
            resultSampleCount = core.decode_result_sample_count( ...
                headerBytes, ...
                protocol, ...
                commandSampleCount, ...
                runName);

            payloadByteCount = resultSampleCount * protocol.sampleByteCount;
            payloadBytes = core.read_streamed_payload_bytes( ...
                tcpClient, ...
                appliedCommand, ...
                initialCommandCount, ...
                payloadByteCount, ...
                protocol, ...
                mcu, ...
                runName);

            rawRun = core.decode_result_samples( ...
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

        function tcpClient = open_mcu_tcp_client(mcu)
        endpoints = core.build_mcu_endpoint_candidates(mcu);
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
            core.describe_mcu_endpoint(mcu), ...
            port, ...
            lastConnectionError.message);
        end

        function endpoints = build_mcu_endpoint_candidates(mcu)
        endpoints = strings(0, 1);

        if core.struct_has_member(mcu, "host")
            endpoints = core.append_nonempty_unique_endpoint(endpoints, mcu.host);
        end

        if core.struct_has_member(mcu, "hostname")
            endpoints = core.append_nonempty_unique_endpoint(endpoints, mcu.hostname);
        end

        if core.struct_has_member(mcu, "ip")
            endpoints = core.append_nonempty_unique_endpoint(endpoints, mcu.ip);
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
                core.write_command_samples( ...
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
        core.write_uint32_le(tcpClient, protocol.requestMagic);
        core.write_uint16_le(tcpClient, protocol.protocolVersion);
        core.write_uint16_le(tcpClient, uint16(protocol.commandByteCount));
        core.write_uint32_le(tcpClient, uint32(commandSampleCount));
        core.write_uint32_le(tcpClient, protocol.endianMarker);
        core.write_uint32_le(tcpClient, protocol.schemaId);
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
        positionFirstByte = yFirstByte + 4;

        rawRun = struct();
        rawRun.t = typecast(reshape(sampleBytes(1:4, :), [], 1), 'uint32');
        rawRun.t = rawRun.t(:);
        rawRun.u = core.decode_command_echo_samples( ...
            sampleBytes(commandFirstByte:commandLastByte, :), ...
            protocol.commandDataType);
        rawRun.y = double(typecast(reshape(sampleBytes(yFirstByte:(yFirstByte + 3), :), [], 1), 'single'));
        rawRun.y = rawRun.y(:);
        rawRun.positionRad = double(typecast(reshape(sampleBytes(positionFirstByte:(positionFirstByte + 3), :), [], 1), 'single'));
        rawRun.positionRad = rawRun.positionRad(:);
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

        function validate_acquisition(rawRun, appliedCommand, sampleRateHz, runName)
        sampleCount = numel(appliedCommand);
        if sampleCount < 2
            error("SYSID:TooFewSamples", ...
                "Run '%s' has %.0f applied-command samples. At least 2 samples are required.", ...
                runName, ...
                sampleCount);
        end

        channelNames = ["t", "u", "y", "positionRad"];
        for channelIndex = 1:numel(channelNames)
            channelName = channelNames(channelIndex);
            if numel(rawRun.(channelName)) ~= sampleCount
                error("SYSID:RunLengthMismatch", ...
                    "Run '%s' has %.0f applied-command samples and %.0f %s samples.", ...
                    runName, ...
                    sampleCount, ...
                    numel(rawRun.(channelName)), ...
                    channelName);
            end
        end

        core.validate_command_echo(rawRun.u(:), appliedCommand(:), runName);
        core.validate_timestamps(rawRun.t(:), sampleRateHz, runName);
        end

        function validate_command_echo(returnedCommand, appliedCommand, runName)
        if numel(returnedCommand) ~= numel(appliedCommand)
            error("SYSID:CommandEchoLengthMismatch", ...
                "Run '%s' returned %.0f command samples but applied command has %.0f.", ...
                runName, ...
                numel(returnedCommand), ...
                numel(appliedCommand));
        end

        if isequal(double(returnedCommand), double(appliedCommand))
            return
        end

        error("SYSID:CommandEchoMismatch", ...
            "Run '%s' command echo does not match the applied command vector.", ...
            runName);
        end

        function validate_timestamps(t, sampleRateHz, runName)
        core.validate_finite_vector(t, "t", runName);

        dt = double(core.calculate_uint32_elapsed_diff(t));
        if all(dt > 0)
            core.validate_sample_period(dt, sampleRateHz, runName);
            return
        end

        error("SYSID:TimestampNotIncreasing", ...
            "Run '%s' timestamps must be strictly increasing.", ...
            runName);
        end

        function dt = calculate_uint32_elapsed_diff(t)
        t = uint32(t(:));
        previousTimestamp = uint64(t(1:(end - 1)));
        currentTimestamp = uint64(t(2:end));
        dt = currentTimestamp - previousTimestamp;
        wrapped = currentTimestamp < previousTimestamp;
        dt(wrapped) = currentTimestamp(wrapped) + (uint64(2^32) - previousTimestamp(wrapped));
        dt = uint32(dt);
        end

        function validate_sample_period(dtUs, sampleRateHz, runName)
        nominalSamplePeriodUs = 1e6 / sampleRateHz;
        maxTimingErrorUs = 0.5 * nominalSamplePeriodUs;
        maxObservedErrorUs = max(abs(dtUs - nominalSamplePeriodUs));

        if maxObservedErrorUs <= maxTimingErrorUs
            return
        end

        error("SYSID:TimingJitterTooLarge", ...
            "Run '%s' exceeded timing tolerance. Max timing error was %.2f us; limit is %.2f us.", ...
            runName, ...
            maxObservedErrorUs, ...
            maxTimingErrorUs);
        end

        function validate_no_gross_isolated_spikes(values, fieldName, runName)
        values = double(values(:));
        if numel(values) < 3
            return
        end

        valueSpan = max(values) - min(values);
        if valueSpan == 0
            return
        end

        largeCenterJump = 0.75 * valueSpan;
        smallNeighborJump = 0.10 * valueSpan;

        for k = 2:(numel(values) - 1)
            leftValue = values(k - 1);
            centerValue = values(k);
            rightValue = values(k + 1);
            neighborJump = abs(rightValue - leftValue);
            centerJump = min(abs(centerValue - leftValue), abs(centerValue - rightValue));

            if centerJump > largeCenterJump && neighborJump < smallNeighborJump
                error("SYSID:GrossIsolatedSpike", ...
                    "Run '%s' field '%s' has a gross isolated spike at sample %.0f.", ...
                    runName, ...
                    fieldName, ...
                    k);
            end
        end
        end

        function isOutputSanityException = is_output_sanity_exception(exception)
        outputSanityExceptionIdentifiers = [ ...
            "SYSID:NonFiniteRunValues", ...
            "SYSID:GrossIsolatedSpike", ...
            "SYSID:RobustIsolatedOutputSpike"];

        isOutputSanityException = any(outputSanityExceptionIdentifiers == string(exception.identifier));
        end

        function validate_no_robust_isolated_output_spikes(values, runName, acceptanceMargin)
        values = double(values(:));
        if numel(values) < 5
            return
        end

        dy = diff(values);
        if numel(dy) < 4
            return
        end

        stepScale = core.calculate_robust_signal_spread(dy);
        if stepScale <= eps
            return
        end

        outputSpan = max(values) - min(values);
        if outputSpan <= eps
            return
        end

        noiseBasedJumpLimit = median(abs(dy)) + ...
            max(6, 1 / max(acceptanceMargin, eps)) * stepScale;
        materialJumpLimit = acceptanceMargin * outputSpan;
        jumpLimit = max(noiseBasedJumpLimit, materialJumpLimit);

        for k = 2:(numel(values) - 1)
            leftJump = abs(values(k) - values(k - 1));
            rightJump = abs(values(k + 1) - values(k));
            neighborJump = abs(values(k + 1) - values(k - 1));

            if leftJump > jumpLimit && rightJump > jumpLimit && ...
                    neighborJump <= 0.25 * max(leftJump, rightJump)
                error("SYSID:RobustIsolatedOutputSpike", ...
                    "Run '%s' output has a material isolated spike near sample %.0f.", ...
                    runName, ...
                    k);
            end
        end
        end

        function spread = calculate_robust_signal_spread(values)
        values = values(:);
        medianValue = median(values);
        spread = 1.4826 * median(abs(values - medianValue));
        if spread <= eps
            spread = std(values, 0);
        end
        end
    end
end
