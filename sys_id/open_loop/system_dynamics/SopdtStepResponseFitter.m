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

        if stepDuration <= 6 * pi * sampleTimeSeconds
            error('SystemDynamics:StepWindowTooShort', ...
                'Post-step window is too short to resolve second-order dynamics.');
        end
        % Fit dimensionless signals so radians and command units do not scale
        % the optimizer differently. Restore physical gain and covariance below.
        input = double(t >= stepStartTime);
        gainScale = yDelta / commandDelta;
        data = iddata((output - yInitial) / yDelta, input, sampleTimeSeconds);
        data.InterSample = 'zoh';
        options = procestOptions('Display', 'off', 'Focus', 'simulation', ...
            'InitialCondition', 'zero', 'InputOffset', 0, 'OutputOffset', 0, ...
            'DisturbanceModel', 'none');
        responseSnr = abs(yDelta) / max(baselineNoise, noiseResolution);
        if baselineNoise <= noiseResolution
            responseSnr = Inf;
        end
        maximumInputDelay = stepDuration - 6 * pi * sampleTimeSeconds;
        % Keep MATLAB's native initialization; retry within the observable
        % window only if the first fit fails the existing acceptance checks.
        for bounded = [false, true]
            initialModel = idproc('P2DU');
            initialModel.Structure.Zeta.Minimum = .001;
            initialModel.Structure.Zeta.Maximum = 1 - eps;
            if bounded
                initialModel.Structure.Tw.Minimum = 3 * sampleTimeSeconds;
                initialModel.Structure.Tw.Maximum = stepDuration / (2 * pi);
                initialModel.Structure.Td.Maximum = maximumInputDelay;
            end
            model = procest(data, initialModel, options);
            if model.Td == 0
                model.Structure.Td.Free = false;
                model = procest(data, model, options);
            end
            fittedOutput = yInitial + yDelta * lsim(tf(model), input, ...
                (0:numel(t)-1).' * sampleTimeSeconds, 'zoh');
            residual = output - fittedOutput;
            metrics = SopdtStepResponseFitter.dynamics(model);
            metrics(1) = gainScale * metrics(1);
            quality = struct('ResponseMagnitude', abs(yDelta), ...
                'BaselineNoiseSigma', baselineNoise, 'BaselineNoiseResolution', noiseResolution, ...
                'ResponseSnr', responseSnr, 'TauSampleCount', metrics(3) / sampleTimeSeconds, ...
                'TauCoverage', (stepDuration - model.Td) / metrics(3), ...
                'NaturalPeriodCoverage', (stepDuration - model.Td) / (2 * pi * model.Tw), ...
                'RSquared', 1 - sum(residual.^2) / max(sum((output - mean(output)).^2), eps), ...
                'NormalizedRmse', sqrt(mean(residual.^2)) / abs(yDelta));
            samplingResolved = model.Tw > 3 * sampleTimeSeconds * (1 + sqrt(eps));
            windowResolved = quality.NaturalPeriodCoverage > 1 + sqrt(eps) && quality.TauCoverage >= .5;
            fitAcceptable = quality.RSquared >= .70 && quality.NormalizedRmse <= .35;
            if samplingResolved && windowResolved && fitAcceptable
                break
            end
        end
        if ~samplingResolved
            error('SystemDynamics:SopdtUnderSampled', ...
                'Fitted natural-frequency time scale is at or below the three-sample resolution bound.');
        end
        if ~windowResolved
            error('SystemDynamics:SopdtWindowTooShort', ...
                ['Fitted delay %.4g s, natural period %.4g s, decay time %.4g s: ' ...
                '%.4g s of post-delay data resolves %.3g periods and %.3g decay time constants. ' ...
                'The fitted dynamics are not resolved by this capture.'], ...
                model.Td, 2*pi*model.Tw, metrics(3), stepDuration-model.Td, ...
                quality.NaturalPeriodCoverage, quality.TauCoverage);
        end
        if ~fitAcceptable
            error('SystemDynamics:PoorSopdtFit', ...
                'SOPDT fit quality is insufficient: R^2 %.3f, normalized RMSE %.3f.', ...
                quality.RSquared, quality.NormalizedRmse);
        end
        [model, metricErrors] = SopdtStepResponseFitter.physical_uncertainty(model, gainScale);
        lowerConfidence = metrics - 1.95996398454005 * metricErrors;
        upperConfidence = metrics + 1.95996398454005 * metricErrors;
        lowerConfidence(2:4) = max(lowerConfidence(2:4), 0);
        limits = struct('MinimumTauSamples', 3, 'MinimumTauCoverage', .5, ...
            'MinimumTau', 3 * sampleTimeSeconds, ...
            'MaximumInputDelay', maximumInputDelay, ...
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
        function [model, metricErrors] = physical_uncertainty(model, gainScale)
        factors = getcov(model, 'factors');
        freeCount = nnz(factors.Free);
        if numel(factors.Free) ~= 4 || freeCount == 0 || ...
                ~isequal(size(factors.R), [freeCount, freeCount]) || ...
                ~isequal(size(factors.T), [freeCount, freeCount]) || ...
                any(~isfinite([factors.R(:); factors.T(:)])) || rank(factors.R) < freeCount
            error('SystemDynamics:UncertainSopdtFit', ...
                'Second-order parameter uncertainty is not identifiable from this capture.');
        end
        % P2DU parameter order is Kp, Tw, Zeta, Td. Transform gain and its
        % covariance together, retaining the well-scaled information factor R.
        parameterScales = [gainScale; 1; 1; 1];
        factors.T = diag(parameterScales(factors.Free)) * factors.T;
        model.Kp = gainScale * model.Kp;
        model = setcov(model, factors);
        parameters = getpvec(model);
        gradient = zeros(4);
        gradient(1, 1) = 1;
        gradient(2, 4) = 1;
        gradient(3, 2:3) = [1 / model.Zeta, -model.Tw / model.Zeta^2];
        parameterNames = ["Tw", "Zeta"];
        for index = 2:3
            delta = eps^(1/3) * max(abs(parameters(index)), 1);
            lower = parameters;
            upper = parameters;
            bounds = model.Structure.(parameterNames(index-1));
            lower(index) = max(parameters(index) - delta, bounds.Minimum);
            upper(index) = min(parameters(index) + delta, bounds.Maximum);
            gradient(4, index) = (bandwidth(setpvec(model, upper)) - ...
                bandwidth(setpvec(model, lower))) / (2 * pi * (upper(index) - lower(index)));
        end
        responseFactor = (gradient(:, factors.Free) * factors.T) / factors.R;
        metricErrors = sqrt(sum(responseFactor.^2, 2));
        if any(~isfinite(metricErrors))
            error('SystemDynamics:UncertainSopdtFit', ...
                'Second-order metric uncertainty could not be estimated.');
        end
        end

        function values = dynamics(model)
        values = [model.Kp; model.Td; model.Tw / model.Zeta; bandwidth(model) / (2 * pi)];
        end
    end
end
