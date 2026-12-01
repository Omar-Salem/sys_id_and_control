classdef RunData
    properties (Constant)
        MicrosecondsPerSecond = 1e6
    end
    methods (Static)
        function tSeconds = elapsed_time_seconds(tRaw)
        tRaw = tRaw(:);
        if isempty(tRaw)
            error("SYSID:EmptyTimestampVector", ...
                "Hardware run returned no timestamp samples.");
        end

        tSeconds = [0; cumsum(signals.RunData.calculate_uint32_elapsed_diff(tRaw))] / ...
            signals.RunData.MicrosecondsPerSecond;
        end

        function dt = calculate_uint32_elapsed_diff(t)
        t = double(t(:));
        previousTimestamp = t(1:(end - 1));
        currentTimestamp = t(2:end);
        dt = currentTimestamp - previousTimestamp;
        wrapped = currentTimestamp < previousTimestamp;
        dt(wrapped) = currentTimestamp(wrapped) + (2^32 - previousTimestamp(wrapped));
        end

        function ratio = calculate_safe_ratio(numerator, denominator)
        ratio = nan(size(numerator));
        validMask = isfinite(numerator) & isfinite(denominator) & denominator ~= 0;
        ratio(validMask) = numerator(validMask) ./ denominator(validMask);
        end

        function output = primary_output(rawRun)
        % The primary channel is the filtered measurement, including pass-through.
        outputMatrix = rawRun.y;
        if isvector(outputMatrix) && numel(rawRun.t)>1
            output = outputMatrix(:);
            return
        end

        output = outputMatrix(:, 1);
        end

        function inputs = model_inputs(rawRun,cfg)
        inputs=[double(rawRun.u),double(rawRun.y(:,config.SignalConfig.disturbance_indices(cfg)))];
        end

        function outputs = model_outputs(rawRun,cfg)
        outputs=double(rawRun.y(:,config.SignalConfig.model_output_indices(cfg)));
        end

        function output = operational_outputs(rawRun, cfg)
        outputMatrix = rawRun.y;
        if isvector(outputMatrix)
            outputMatrix = outputMatrix(:);
        end
        output = outputMatrix(:, config.SignalConfig.operational_output_indices(cfg));
        end
    end
end
