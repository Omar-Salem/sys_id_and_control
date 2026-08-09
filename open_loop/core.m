classdef core
    methods (Static)
        function cfg = build_cfg()
        cfg = core.ProjectConfig.build_cfg();
        end

        function protocol = build_firmware_protocol_contract(actuatorCfg)
        protocol = core.Firmware.build_firmware_protocol_contract(actuatorCfg);
        end

        function rawRun = acquire_raw_run(cfg, protocol, appliedCommand, runName)
        rawRun = core.Firmware.read_hardware_run(cfg.mcu, protocol, appliedCommand, runName);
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
        commandSpan = core.ActuatorCommand.calculate_actuator_command_span(actuatorCfg);
        end

        function commandValues = cast_actuator_command_values(actuatorCfg, commandValues)
        commandValues = core.ActuatorCommand.cast_actuator_command_values(actuatorCfg, commandValues);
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
        endpointText = core.Firmware.describe_mcu_endpoint(mcu);
        end
    end

    methods (Static, Access = private)
        function validate_acquisition(rawRun, appliedCommand, sampleRateHz, runName)
        sampleCount = numel(appliedCommand);
        if sampleCount < 2
            error("SYSID:TooFewSamples", ...
                "Run '%s' has %.0f applied-command samples. At least 2 samples are required.", ...
                runName, ...
                sampleCount);
        end

        channelNames = ["t", "u", "y"];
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
