classdef SopdtStepResponseFitter
    properties (Access=private)
        Settings
    end
    methods
        function obj=SopdtStepResponseFitter(settings)
        obj.Settings=settings;
        end
        function result = run(obj, dataset)
        rawRun = dataset.RawRun;
        commandDelta = dataset.CommandDelta;
        stepStartTime = dataset.InputTiming.StepStartTimeSeconds;
        stepDuration = dataset.InputTiming.StepDurationSeconds;
        sampleTimeSeconds = dataset.SampleTimeSeconds;
        t = signals.RunData.elapsed_time_seconds(rawRun.t);
        output = signals.RunData.primary_output(rawRun);
        baseline = t < stepStartTime;
        if ~any(baseline)
            error('SystemDynamics:MissingBaselineWindow', ...
                'Step response fit needs a pre-step baseline.');
        end
        yInitial = mean(output(baseline));
        yFinal = mean(output(StepResponseAnalysis.steady_window_indices(numel(output))));
        yDelta = yFinal - yInitial;
        baselineNoise = signals.robust_standard_deviation(reshape(output(baseline),[],1), 1);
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
            postStep=t>=stepStartTime;
            firstPeriod=postStep & t<=stepStartTime+model.Td+2*pi*model.Tw;
            windows={postStep,firstPeriod};
            windowRSquared=zeros(1,numel(windows));
            windowRmse=zeros(1,numel(windows));
            for index=1:numel(windows)
                measured=output(windows{index});
                windowResidual=residual(windows{index});
                windowRSquared(index)=1-sum(windowResidual.^2)/max(sum((measured-mean(measured)).^2),eps);
                windowRmse(index)=sqrt(mean(windowResidual.^2))/abs(yDelta);
            end
            metrics = SopdtStepResponseFitter.dynamics(model);
            metrics(1) = gainScale * metrics(1);
            quality = struct('ResponseMagnitude', abs(yDelta), ...
                'BaselineNoiseSigma', baselineNoise, 'BaselineNoiseResolution', noiseResolution, ...
                'ResponseSnr', responseSnr, 'TauSampleCount', metrics(3) / sampleTimeSeconds, ...
                'TauCoverage', (stepDuration - model.Td) / metrics(3), ...
                'NaturalPeriodCoverage', (stepDuration - model.Td) / (2 * pi * model.Tw), ...
                'RSquared', windowRSquared(1), ...
                'NormalizedRmse', windowRmse(1), ...
                'FirstPeriodRSquared',windowRSquared(2),'FirstPeriodNormalizedRmse',windowRmse(2));
            samplingResolved = model.Tw > 3 * sampleTimeSeconds * (1 + sqrt(eps));
            windowResolved = quality.NaturalPeriodCoverage > 1 + sqrt(eps) && quality.TauCoverage >= .5;
            fitAcceptable=all(windowRSquared>=obj.Settings.minimumRSquared) && ...
                all(windowRmse<=obj.Settings.maximumNormalizedRmse);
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
                ['SOPDT rejected: post-step R^2 %.3f, NRMSE %.3f; first-period R^2 %.3f, NRMSE %.3f. ' ...
                'Each window requires R^2 >= %.3f and NRMSE <= %.3f.'], ...
                windowRSquared(1),windowRmse(1),windowRSquared(2),windowRmse(2), ...
                obj.Settings.minimumRSquared,obj.Settings.maximumNormalizedRmse);
        end
        shape=StepResponseAnalysis.shape_diagnostics(t,output,fittedOutput, ...
            stepStartTime,yInitial,yFinal,obj.Settings.featureNoiseSigmaMultiplier);
        fprintf('Shape validation: measured/fitted three-extrema resolved = %d/%d.\n', ...
            shape.MeasuredResolved,shape.FittedResolved);
        disp(shape.Comparison);
        shape=StepResponseAnalysis.validate_shape(shape,obj.Settings,sampleTimeSeconds);
        [model, metricErrors] = SopdtStepResponseFitter.physical_uncertainty(model, gainScale);
        confidenceLevel = StepResponseAnalysis.ConfidenceLevel;
        quantile = norminv((1 + confidenceLevel) / 2);
        lowerConfidence = metrics - quantile * metricErrors;
        upperConfidence = metrics + quantile * metricErrors;
        lowerConfidence(2:4) = max(lowerConfidence(2:4), 0);
        limits = struct('MinimumTauSamples', 3, 'MinimumTauCoverage', .5, ...
            'MinimumTau', 3 * sampleTimeSeconds, ...
            'MaximumInputDelay', maximumInputDelay, ...
            'ResponseWindow', stepDuration,'MinimumRSquared',obj.Settings.minimumRSquared, ...
            'MaximumNormalizedRmse',obj.Settings.maximumNormalizedRmse);
        % MATLAB's default settling band is 2% of the steady-state change.
        % The fitted model includes input delay; time is relative to step onset.
        responseInfo = stepinfo(model);
        result = struct('ModelName', 'SOPDT', 'Model', model, ...
            'Gain', metrics(1), 'InputDelay', metrics(2), 'Tau', metrics(3), ...
            'SettlingTime', responseInfo.SettlingTime, 'RiseTimeSeconds',responseInfo.RiseTime, 'BandwidthHz', metrics(4), ...
            'NaturalFrequencyRadPerSecond', 1 / model.Tw, 'DampingRatio', model.Zeta, ...
            'GainLowerConfidence', lowerConfidence(1), 'GainUpperConfidence', upperConfidence(1), ...
            'InputDelayLowerConfidence', lowerConfidence(2), 'InputDelayUpperConfidence', upperConfidence(2), ...
            'TauLowerConfidence', lowerConfidence(3), 'TauUpperConfidence', upperConfidence(3), ...
            'BandwidthLowerConfidenceHz', lowerConfidence(4), ...
            'BandwidthUpperConfidenceHz', upperConfidence(4), 'ConfidenceLevel', confidenceLevel, ...
            'TimeSeconds', t, 'Output', output, 'FittedOutput', fittedOutput, ...
            'Residual', residual, 'YInitial', yInitial, 'YFinal', yFinal, 'YDelta', yDelta, ...
            'FitQuality', quality, 'FitLimits', limits,'ShapeDiagnostics',shape);
        result.BaselineCommand = dataset.BaselineCommand;
        result.StepCommand = dataset.StepCommand;
        result.CommandDelta = dataset.CommandDelta;
        result.StepStartTime = dataset.InputTiming.StepStartTimeSeconds;
        result.StepDuration = dataset.InputTiming.StepDurationSeconds;
        result.TotalDuration = dataset.InputTiming.TotalDurationSeconds;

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
        % P2DU parameter order is Kp, Tw, Zeta, Td.
        parameterScales = [gainScale; 1; 1; 1];
        model = translatecov(@(value) setpvec(value, getpvec(value).*parameterScales), model);
        factors = getcov(model, 'factors');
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
