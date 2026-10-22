function assessment = assess_aeropendulum_rest(pre, tail, sampleRateHz, toleranceDegrees)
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
