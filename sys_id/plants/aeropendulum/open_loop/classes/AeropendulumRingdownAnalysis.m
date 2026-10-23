classdef AeropendulumRingdownAnalysis
    methods (Static)
        function result = run(rawRun, sampleRateHz, options)
        % Estimate passive small-angle dynamics from a motor-off free-decay capture.
        arguments
            rawRun struct
            sampleRateHz (1, 1) double {mustBeFinite, mustBePositive}
            options.Report (1, 1) logical = true
        end
        acquisition.RunValidator.validate_finite_vector(rawRun.y, "y", "motor-off ringdown");
        if size(rawRun.y, 1) < 4
            error('AeropendulumRingdown:TooFewSamples', 'Ringdown needs at least four samples.');
        end
        timeSeconds = signals.RunData.elapsed_time_seconds(rawRun.t);
        angleRadians = double(rawRun.y(:, 1));
        tailStartIndex = max( ...
            1, ...
            floor(0.8 * numel(angleRadians)) + 1);
        settledTailRadians = angleRadians(tailStartIndex:end);
        equilibriumAngleRadians = median(settledTailRadians);
        centeredAngleRadians = angleRadians - equilibriumAngleRadians;
        secondDifferenceRadians = diff(centeredAngleRadians, 2);
        secondDifferenceMedian = median(secondDifferenceRadians);
        angleNoiseRadians = 1.4826 * median(abs( ...
            secondDifferenceRadians - secondDifferenceMedian)) / sqrt(6);
        minimumPeakHeightRadians = max( ...
            5 * angleNoiseRadians, ...
            0.02 * max(abs(centeredAngleRadians)));
        minimumPeakSeparationSamples = max( ...
            1, ...
            round(0.1 * sampleRateHz));

        positivePeakIndices = select_spaced_peaks( ...
            centeredAngleRadians, ...
            minimumPeakHeightRadians, ...
            minimumPeakSeparationSamples);
        negativePeakIndices = select_spaced_peaks( ...
            -centeredAngleRadians, ...
            minimumPeakHeightRadians, ...
            minimumPeakSeparationSamples);
        if numel(positivePeakIndices) >= numel(negativePeakIndices)
            peakIndices = positivePeakIndices;
            peakPolarity = "positive";
        else
            peakIndices = negativePeakIndices;
            peakPolarity = "negative";
        end

        % Use small-angle peaks for the linear free-decay parameter approximation.
        peakIndices = peakIndices(abs(centeredAngleRadians(peakIndices)) <= deg2rad(15));
        minimumPeakCount = 4;
        if numel(peakIndices) < minimumPeakCount
            error("AeropendulumDropTest:InsufficientRingdownPeaks", ...
                "Found %.0f usable same-side peaks; at least %.0f are needed. " + ...
                "Increase dropTest.captureDurationSeconds or check the angle signal.", ...
                numel(peakIndices), ...
                minimumPeakCount);
        end

        peakTimesSeconds = timeSeconds(peakIndices);
        if peakPolarity == "positive"
            peakAmplitudesRadians = centeredAngleRadians(peakIndices);
        else
            peakAmplitudesRadians = -centeredAngleRadians(peakIndices);
        end
        cycleIndex = (0:(numel(peakIndices) - 1)).';
        logPeakAmplitudes = log(peakAmplitudesRadians);
        logAmplitudeFitCoefficients = polyfit(cycleIndex, logPeakAmplitudes, 1);
        logAmplitudeFit = polyval(logAmplitudeFitCoefficients, cycleIndex);
        logarithmicDecrement = -logAmplitudeFitCoefficients(1);
        if logarithmicDecrement <= 0
            error("AeropendulumDropTest:NonDecayingRingdown", ...
                "Detected peak amplitudes do not show a decaying ringdown.");
        end

        peakTimeFitCoefficients = polyfit(cycleIndex, peakTimesSeconds, 1);
        dampedPeriodSeconds = peakTimeFitCoefficients(1);
        if dampedPeriodSeconds <= 0
            error("AeropendulumDropTest:InvalidDampedPeriod", ...
                "The detected peak times do not produce a positive damped period.");
        end

        dampingRatio = logarithmicDecrement / sqrt( ...
            (2 * pi)^2 + logarithmicDecrement^2);
        dampedNaturalFrequencyRadPerSecond = 2 * pi / dampedPeriodSeconds;
        naturalFrequencyRadPerSecond = dampedNaturalFrequencyRadPerSecond / ...
            sqrt(1 - dampingRatio^2);
        gravityGainEstimate = naturalFrequencyRadPerSecond^2;
        dampingEstimate = 2 * dampingRatio * naturalFrequencyRadPerSecond;

        peakAnglesRadians = centeredAngleRadians(peakIndices);
        peakTable = table( ...
            peakTimesSeconds, ...
            peakAnglesRadians, ...
            peakAmplitudesRadians, ...
            logPeakAmplitudes, ...
            'VariableNames', { ...
            'timeSeconds', ...
            'angleFromEquilibriumRadians', ...
            'amplitudeRadians', ...
            'logAmplitude'});

        if options.Report
        fprintf("\nLogarithmic-decrement drop-test estimate:\n");
        fprintf("  equilibrium angle : %.4f rad\n", equilibriumAngleRadians);
        fprintf("  usable peaks      : %.0f (%s side)\n", ...
            numel(peakIndices), peakPolarity);
        fprintf("  log decrement     : %.5f per cycle\n", logarithmicDecrement);
        fprintf("  damping ratio     : %.5f\n", dampingRatio);
        fprintf("  damped frequency  : %.4f rad/s\n", ...
            dampedNaturalFrequencyRadPerSecond);
        fprintf("  natural frequency : %.4f rad/s\n", ...
            naturalFrequencyRadPerSecond);
        fprintf("  gravityGain       : %.4f rad/s^2\n", gravityGainEstimate);
        fprintf("  damping           : %.4f 1/s\n", dampingEstimate);

        figure("Name", "Aeropendulum Drop-Test Ringdown", "NumberTitle", "off");
        tiledlayout(2, 1);
        nexttile;
        plot(timeSeconds, centeredAngleRadians, "Color", [0.35, 0.35, 0.35]);
        hold on;
        yline(0, "--k", "Equilibrium");
        plot(peakTimesSeconds, peakAnglesRadians, "ro", "MarkerFaceColor", "r");
        ylabel("Angle from equilibrium (rad)");
        title("Motor-Off Free Decay");
        grid on;
        legend("Measured angle", "Equilibrium", "Selected peaks", ...
            "Location", "best");

        nexttile;
        plot(cycleIndex, logPeakAmplitudes, "ko", "MarkerFaceColor", "k");
        hold on;
        plot(cycleIndex, logAmplitudeFit, "r-");
        xlabel("Cycle index");
        ylabel("Log peak amplitude");
        title(sprintf("Logarithmic decrement = %.4f per cycle", ...
            logarithmicDecrement));
        grid on;
        legend("Measured peaks", "Linear fit", "Location", "best");

        end
        result = struct( ...
            "timeSeconds", timeSeconds, ...
            "angleRadians", angleRadians, ...
            "equilibriumAngleRadians", equilibriumAngleRadians, ...
            "peakTable", peakTable, ...
            "peakPolarity", peakPolarity, ...
            "logAmplitudeFitCoefficients", logAmplitudeFitCoefficients, ...
            "logarithmicDecrement", logarithmicDecrement, ...
            "dampingRatio", dampingRatio, ...
            "dampedPeriodSeconds", dampedPeriodSeconds, ...
            "dampedNaturalFrequencyRadPerSecond", dampedNaturalFrequencyRadPerSecond, ...
            "naturalFrequencyRadPerSecond", naturalFrequencyRadPerSecond, ...
            "gravityGainEstimate", gravityGainEstimate, ...
            "dampingEstimate", dampingEstimate);
        end

    end
end

function peakIndices = select_spaced_peaks( ...
        signal, minimumPeakHeight, minimumSeparationSamples)
sampleCount = numel(signal);
if sampleCount < 3
    peakIndices = zeros(0, 1);
    return
end

localPeakMask = signal(2:(end - 1)) > signal(1:(end - 2)) & ...
    signal(2:(end - 1)) >= signal(3:end);
candidateIndices = find(localPeakMask) + 1;
candidateIndices = candidateIndices( ...
    signal(candidateIndices) >= minimumPeakHeight);
if isempty(candidateIndices)
    peakIndices = zeros(0, 1);
    return
end

[~, candidateOrder] = sort(signal(candidateIndices), "descend");
selectedIndices = zeros(0, 1);
for orderIndex = 1:numel(candidateOrder)
    candidateIndex = candidateIndices(candidateOrder(orderIndex));
    if isempty(selectedIndices) || all(abs( ...
            candidateIndex - selectedIndices) >= minimumSeparationSamples)
        selectedIndices(end + 1, 1) = candidateIndex;
    end
end
peakIndices = sort(selectedIndices);
end
