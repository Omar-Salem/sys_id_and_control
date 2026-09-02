classdef RunValidator
    methods (Static)
        function validate_acquisition(rawRun, appliedInput, protocol, sampleRateHz, runName)
        commandColumnCount = core.RunValidator.read_protocol_positive_integer( ...
            protocol, ...
            "commandColumnCount");
        outputColumnCount = core.RunValidator.read_protocol_positive_integer( ...
            protocol, ...
            "outputColumnCount");
        sampleCount = core.RunValidator.validate_applied_input_shape( ...
            appliedInput, ...
            commandColumnCount, ...
            runName);
        if sampleCount < 2
            error("SYSID:TooFewSamples", ...
                "Run '%s' has %.0f applied-input samples. At least 2 samples are required.", ...
                runName, ...
                sampleCount);
        end

        core.RunValidator.validate_channel_shape( ...
            rawRun.t, ...
            sampleCount, ...
            1, ...
            "t", ...
            runName);
        core.RunValidator.validate_channel_shape( ...
            rawRun.u, ...
            sampleCount, ...
            commandColumnCount, ...
            "u", ...
            runName);
        core.RunValidator.validate_channel_shape( ...
            rawRun.y, ...
            sampleCount, ...
            outputColumnCount, ...
            "y", ...
            runName);

        core.RunValidator.validate_command_echo(rawRun.u(:), appliedInput(:), runName);
        core.RunValidator.validate_timestamps(rawRun.t(:), sampleRateHz, runName);
        end

        function validate_finite_vector(values, fieldName, runName)
        if all(isfinite(values(:)))
            return
        end

        error("SYSID:NonFiniteRunValues", ...
            "Run '%s' field '%s' contains NaN or Inf.", ...
            runName, ...
            fieldName);
        end

        function validate_output_sanity(rawRun, runName, outputSanity)
        y = core.RunValidator.as_channel_matrix(rawRun.y);
        core.RunValidator.validate_finite_vector(y, "y", runName);

        for channelIndex = 1:size(y, 2)
            fieldName = sprintf("y(:,%.0f)", channelIndex);
            core.RunValidator.validate_no_gross_isolated_spikes( ...
                y(:, channelIndex), ...
                fieldName, ...
                runName);
            core.RunValidator.validate_no_robust_isolated_output_spikes( ...
                y(:, channelIndex), ...
                fieldName, ...
                runName, ...
                outputSanity);
        end
        end

        function isOutputSanityException = is_output_sanity_exception(exception)
        outputSanityExceptionIdentifiers = [ ...
            "SYSID:NonFiniteRunValues", ...
            "SYSID:GrossIsolatedSpike", ...
            "SYSID:RobustIsolatedOutputSpike"];

        isOutputSanityException = any(outputSanityExceptionIdentifiers == string(exception.identifier));
        end
    end

    methods (Static, Access = private)
        function validate_command_echo(returnedCommand, appliedInput, runName)
        if numel(returnedCommand) ~= numel(appliedInput)
            error("SYSID:CommandEchoLengthMismatch", ...
                "Run '%s' returned %.0f command samples but applied input has %.0f.", ...
                runName, ...
                numel(returnedCommand), ...
                numel(appliedInput));
        end

        if isequal(returnedCommand(:), appliedInput(:))
            return
        end

        error("SYSID:CommandEchoMismatch", ...
            "Run '%s' command echo does not match the applied input vector.", ...
            runName);
        end

        function sampleCount = validate_applied_input_shape( ...
                appliedInput, commandColumnCount, runName)
        if commandColumnCount == 1
            sampleCount = numel(appliedInput);
            return
        end

        if ismatrix(appliedInput) && size(appliedInput, 2) == commandColumnCount
            sampleCount = size(appliedInput, 1);
            return
        end

        error("SYSID:InvalidAppliedInputShape", ...
            "Run '%s' applied input must have %.0f command columns.", ...
            runName, ...
            commandColumnCount);
        end

        function validate_channel_shape( ...
                channelValue, sampleCount, columnCount, channelName, runName)
        expectedElementCount = sampleCount * columnCount;
        if numel(channelValue) ~= expectedElementCount
            error("SYSID:RunLengthMismatch", ...
                "Run '%s' has %.0f applied-input samples and %.0f %s elements; expected %.0f %s elements for %.0f protocol columns.", ...
                runName, ...
                sampleCount, ...
                numel(channelValue), ...
                channelName, ...
                expectedElementCount, ...
                channelName, ...
                columnCount);
        end

        if columnCount == 1
            return
        end

        if ismatrix(channelValue) && ...
                size(channelValue, 1) == sampleCount && ...
                size(channelValue, 2) == columnCount
            return
        end

        error("SYSID:InvalidRunChannelShape", ...
            "Run '%s' %s channel must be %.0f-by-%.0f from the protocol contract.", ...
            runName, ...
            channelName, ...
            sampleCount, ...
            columnCount);
        end

        function value = read_protocol_positive_integer(protocol, fieldName)
        value = protocol.(fieldName);
        if isnumeric(value) && isscalar(value) && ...
                isfinite(value) && value > 0 && value == round(value)
            value = double(value);
            return
        end

        error("SYSID:InvalidFirmwareProtocolContract", ...
            "Firmware protocol field %s must be a positive integer.", ...
            fieldName);
        end

        function validate_timestamps(t, sampleRateHz, runName)
        core.RunValidator.validate_finite_vector(t, "t", runName);

        dt = core.RunValidator.calculate_uint32_elapsed_diff(t);
        if all(dt > 0)
            core.RunValidator.validate_sample_period(dt, sampleRateHz, runName);
            return
        end

        error("SYSID:TimestampNotIncreasing", ...
            "Run '%s' timestamps must be strictly increasing.", ...
            runName);
        end

        function values = as_channel_matrix(values)
        if isvector(values)
            values = values(:);
        end
        end

        function dt = calculate_uint32_elapsed_diff(t)
        t = t(:);
        previousTimestamp = t(1:(end - 1));
        currentTimestamp = t(2:end);
        dt = currentTimestamp - previousTimestamp;
        wrapped = currentTimestamp < previousTimestamp;
        dt(wrapped) = currentTimestamp(wrapped) + (2^32 - previousTimestamp(wrapped));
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
        values = values(:);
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

        function validate_no_robust_isolated_output_spikes( ...
                values, fieldName, runName, outputSanity)
        values = values(:);
        if numel(values) < 5
            return
        end

        dy = diff(values);
        if numel(dy) < 4
            return
        end

        stepScale = core.RunValidator.calculate_robust_signal_spread(dy);
        if stepScale <= eps
            return
        end

        outputSpan = max(values) - min(values);
        if outputSpan <= eps
            return
        end

        isolatedSpikeOutputSpanFraction = outputSanity.isolatedSpikeOutputSpanFraction;
        isolatedSpikeJumpFloor = outputSanity.isolatedSpikeJumpFloor;
        noiseBasedJumpLimit = median(abs(dy)) + ...
            max(6, 1 / isolatedSpikeOutputSpanFraction) * stepScale;
        materialJumpLimit = isolatedSpikeOutputSpanFraction * outputSpan;
        jumpLimit = max([noiseBasedJumpLimit, materialJumpLimit, isolatedSpikeJumpFloor]);

        for k = 2:(numel(values) - 1)
            leftJump = abs(values(k) - values(k - 1));
            rightJump = abs(values(k + 1) - values(k));
            neighborJump = abs(values(k + 1) - values(k - 1));

            if leftJump > jumpLimit && rightJump > jumpLimit && ...
                    neighborJump <= 0.25 * max(leftJump, rightJump)
                error("SYSID:RobustIsolatedOutputSpike", ...
                    "Run '%s' field '%s' has a material isolated spike near sample %.0f.", ...
                    runName, ...
                    fieldName, ...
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
