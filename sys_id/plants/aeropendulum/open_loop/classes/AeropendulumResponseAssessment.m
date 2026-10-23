classdef AeropendulumResponseAssessment
    methods (Static)
        function assessment = rest(pre, tail, sampleRateHz, toleranceDegrees)
        % Assess slow motion rather than raw sensor peak-to-peak noise.
        window = max(1, round(.1 * sampleRateHz));
        pre = movmedian(pre(:), window);
        tail = movmedian(tail(:), window);
        reference = median(pre);
        noise = 1.4826 * median(abs(pre-reference));
        threshold = max(deg2rad(toleranceDegrees), 6 * noise);
        preSpan = diff(prctile(pre, [5 95]));
        tailSpan = diff(prctile(tail, [5 95]));
        shift = abs(median(tail)-reference);
        assessment = struct('BaselineSpanRadians', preSpan, ...
            'RecoverySpanRadians', tailSpan, 'ReturnOffsetRadians', shift, ...
            'ThresholdRadians', threshold, ...
            'BaselineStable', preSpan <= threshold, ...
            'RecoveryStable', tailSpan <= threshold, ...
            'ReturnedToBaseline', shift <= threshold);
        assessment.IsAtRest = assessment.BaselineStable && ...
            assessment.RecoveryStable && assessment.ReturnedToBaseline;
        end

        function assessment = pulse(rawRun, settings, sampleRateHz)
        % Separate movement onset from an identification-sized transient response.
        t = signals.RunData.elapsed_time_seconds(rawRun.t);
        y = unwrap(double(rawRun.y(:, 1)));
        pre = y(t < settings.prePulseSeconds);
        reference = median(pre);
        noise = max(1.4826 * median(abs(pre-reference)), std(pre));
        % Restrict detection to the pulse and its immediate response, excluding late
        % recovery disturbances. Median filtering rejects isolated spikes.
        responseMask = t >= settings.prePulseSeconds & ...
            t <= settings.prePulseSeconds + settings.pulseSeconds + settings.responseWindowSeconds;
        response = max(abs(movmedian(y(responseMask)-reference, ...
            max(1, round(.05*sampleRateHz)))));
        movementThreshold = max(deg2rad(settings.minimumMovementDegrees), 9*noise);
        qualificationThreshold = max(deg2rad(settings.minimumIdentificationResponseDegrees), ...
            settings.minimumResponseToNoiseRatio * noise);
        assessment = struct('ResponseRadians', response, ...
            'MovementThresholdRadians', movementThreshold, ...
            'QualificationThresholdRadians', qualificationThreshold, ...
            'MovementDetected', response >= movementThreshold, ...
            'ResponseQualified', response >= qualificationThreshold);
        end

    end
end
