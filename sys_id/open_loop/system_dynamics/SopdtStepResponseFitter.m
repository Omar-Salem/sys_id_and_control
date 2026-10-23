classdef SopdtStepResponseFitter
    methods
        function result = run(~, rawRun, commandDelta, stepStartTime, stepDuration, sampleTimeSeconds)
        t = signals.RunData.elapsed_time_seconds(rawRun.t);
        output = signals.RunData.primary_output(rawRun);
        baseline = t < stepStartTime;
        if ~any(baseline)
            error('SystemDynamics:MissingBaselineWindow', ...
                'Step response fit needs a pre-step baseline.');
        end
        yInitial = mean(output(baseline));
        yFinal = mean(output(max(1, round(.9 * numel(output))):end));
        yDelta = yFinal - yInitial;
        baselineNoise = 1.4826 * mad(output(baseline), 1);
        noiseResolution = sqrt(eps) * max([abs(output(:)); 1]);
        if abs(yDelta) <= max(5 * baselineNoise, noiseResolution)
            error('SystemDynamics:StepResponseTooSmall', ...
                'No resolvable steady step response above baseline noise.');
        end

        input = commandDelta * double(t >= stepStartTime);
        data = iddata(output - yInitial, input, sampleTimeSeconds);
        data.InterSample = 'zoh';
        initialModel = idproc('P2DU');
        initialModel.Structure.Zeta.Minimum = .001;
        initialModel.Structure.Zeta.Maximum = 1 - eps;
        if stepDuration <= 6 * pi * sampleTimeSeconds
            error('SystemDynamics:StepWindowTooShort', ...
                'Post-step window is too short to resolve second-order dynamics.');
        end
        options = procestOptions('Display', 'off', 'Focus', 'simulation', ...
            'InitialCondition', 'zero', 'InputOffset', 0, 'OutputOffset', 0, ...
            'DisturbanceModel', 'none');
        model = procest(data, initialModel, options);
        if model.Td == 0
            model.Structure.Td.Free = false;
            model = procest(data, model, options);
        end
        if model.Tw / sampleTimeSeconds < 3
            error('SystemDynamics:SopdtUnderSampled', ...
                'Fitted natural-frequency time scale spans fewer than three samples.');
        end
        fittedOutput = yInitial + lsim(tf(model), input, ...
            (0:numel(t)-1).' * sampleTimeSeconds, 'zoh');
        residual = output - fittedOutput;
        metrics = SopdtStepResponseFitter.dynamics(model);
        [parameters, standardErrors] = getpvec(model);
        covariance = getcov(model);
        if isempty(standardErrors) || ~isequal(size(covariance), [4 4]) || ...
                any(~isfinite(covariance), 'all')
            error('SystemDynamics:UncertainSopdtFit', ...
                'Second-order parameter uncertainty could not be estimated.');
        end
        gradient = zeros(4);
        gradient(1, 1) = 1;
        gradient(2, 4) = 1;
        gradient(3, 2:3) = [1 / model.Zeta, -model.Tw / model.Zeta^2];
        for index = 2:3
            delta = eps^(1/3) * max(abs(parameters(index)), 1);
            lower = parameters;
            upper = parameters;
            lower(index) = max(lower(index) - delta, eps);
            upper(index) = upper(index) + delta;
            if index == 3
                lower(index) = max(lower(index), .001);
                upper(index) = min(upper(index), 1 - eps);
            end
            gradient(4, index) = (bandwidth(setpvec(model, upper)) - ...
                bandwidth(setpvec(model, lower))) / (2 * pi * (upper(index) - lower(index)));
        end
        metricErrors = sqrt(max(diag(gradient * covariance * gradient.'), 0));
        lowerConfidence = metrics - 1.95996398454005 * metricErrors;
        upperConfidence = metrics + 1.95996398454005 * metricErrors;
        lowerConfidence(2:4) = max(lowerConfidence(2:4), 0);

        responseSnr = abs(yDelta) / max(baselineNoise, noiseResolution);
        if baselineNoise <= noiseResolution
            responseSnr = Inf;
        end
        quality = struct('ResponseMagnitude', abs(yDelta), ...
            'BaselineNoiseSigma', baselineNoise, 'BaselineNoiseResolution', noiseResolution, ...
            'ResponseSnr', responseSnr, 'TauSampleCount', metrics(3) / sampleTimeSeconds, ...
            'TauCoverage', (stepDuration - model.Td) / metrics(3), ...
            'RSquared', 1 - sum(residual.^2) / max(sum((output - mean(output)).^2), eps), ...
            'NormalizedRmse', sqrt(mean(residual.^2)) / abs(yDelta));
        if (stepDuration - model.Td) / model.Tw < 2 * pi || quality.TauCoverage < .5
            error('SystemDynamics:SopdtWindowTooShort', ...
                'Post-delay data must resolve a natural period and the decay envelope.');
        end
        if quality.RSquared < .70 || quality.NormalizedRmse > .35
            error('SystemDynamics:PoorSopdtFit', ...
                'SOPDT fit quality is insufficient: R^2 %.3f, normalized RMSE %.3f.', ...
                quality.RSquared, quality.NormalizedRmse);
        end
        limits = struct('MinimumTauSamples', 3, 'MinimumTauCoverage', .5, ...
            'MinimumTau', 3 * sampleTimeSeconds, ...
            'MaximumInputDelay', stepDuration, ...
            'ResponseWindow', stepDuration);
        result = struct('ModelName', 'SOPDT', 'Model', model, ...
            'Gain', metrics(1), 'InputDelay', metrics(2), 'Tau', metrics(3), ...
            'SettlingTime', model.Td + 4 * metrics(3), 'BandwidthHz', metrics(4), ...
            'NaturalFrequencyRadPerSecond', 1 / model.Tw, 'DampingRatio', model.Zeta, ...
            'GainLowerConfidence', lowerConfidence(1), 'GainUpperConfidence', upperConfidence(1), ...
            'InputDelayLowerConfidence', lowerConfidence(2), 'InputDelayUpperConfidence', upperConfidence(2), ...
            'TauLowerConfidence', lowerConfidence(3), 'TauUpperConfidence', upperConfidence(3), ...
            'BandwidthLowerConfidenceHz', lowerConfidence(4), ...
            'BandwidthUpperConfidenceHz', upperConfidence(4), 'ConfidenceLevel', .95, ...
            'TimeSeconds', t, 'Output', output, 'FittedOutput', fittedOutput, ...
            'Residual', residual, 'YInitial', yInitial, 'YFinal', yFinal, 'YDelta', yDelta, ...
            'FitQuality', quality, 'FitLimits', limits);
        end
    end

    methods (Static, Access = private)
        function values = dynamics(model)
        values = [model.Kp; model.Td; model.Tw / model.Zeta; bandwidth(model) / (2 * pi)];
        end
    end
end
