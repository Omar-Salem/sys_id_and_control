classdef SopdtStepResponseFitter
    properties (Access=private)
        Settings
    end
    methods
        function obj=SopdtStepResponseFitter(settings)
        obj.Settings=settings;
        end
        function result = run(obj, rawRun, commandDelta, stepStartTime, stepDuration, sampleTimeSeconds)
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
        shape=SopdtStepResponseFitter.shape_diagnostics(t,output,fittedOutput, ...
            stepStartTime,yInitial,yFinal,obj.Settings.featureNoiseSigmaMultiplier);
        fprintf('Shape validation: measured/fitted three-extrema resolved = %d/%d.\n', ...
            shape.MeasuredResolved,shape.FittedResolved);
        disp(shape.Comparison);
        shape=SopdtStepResponseFitter.validate_shape(shape,obj.Settings,sampleTimeSeconds);
        [model, metricErrors] = SopdtStepResponseFitter.physical_uncertainty(model, gainScale);
        lowerConfidence = metrics - 1.95996398454005 * metricErrors;
        upperConfidence = metrics + 1.95996398454005 * metricErrors;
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
            'SettlingTime', responseInfo.SettlingTime, 'BandwidthHz', metrics(4), ...
            'NaturalFrequencyRadPerSecond', 1 / model.Tw, 'DampingRatio', model.Zeta, ...
            'GainLowerConfidence', lowerConfidence(1), 'GainUpperConfidence', upperConfidence(1), ...
            'InputDelayLowerConfidence', lowerConfidence(2), 'InputDelayUpperConfidence', upperConfidence(2), ...
            'TauLowerConfidence', lowerConfidence(3), 'TauUpperConfidence', upperConfidence(3), ...
            'BandwidthLowerConfidenceHz', lowerConfidence(4), ...
            'BandwidthUpperConfidenceHz', upperConfidence(4), 'ConfidenceLevel', .95, ...
            'TimeSeconds', t, 'Output', output, 'FittedOutput', fittedOutput, ...
            'Residual', residual, 'YInitial', yInitial, 'YFinal', yFinal, 'YDelta', yDelta, ...
            'FitQuality', quality, 'FitLimits', limits,'ShapeDiagnostics',shape);
        end
    end

    methods (Static)
        function shape=validate_shape(shape,settings,sampleTime)
        assert(shape.MeasuredResolved,'SystemDynamics:UnresolvedStepShape', ...
            'Step shape unresolved: three significant alternating extrema are required above the measured prominence threshold %.4g.', ...
            shape.NormalizedProminenceThreshold);
        assert(shape.FittedResolved,'SystemDynamics:StepShapeMismatch', ...
            'Step shape mismatch: the fitted response does not reproduce three significant alternating extrema.');
        measured=shape.Comparison.Measured;
        period=measured(4);
        limits=[repmat(settings.maximumFeatureAmplitudeError,3,1); ...
            settings.maximumPeriodRelativeError*period;settings.maximumDecayRatioError; ...
            repmat(max(sampleTime,settings.maximumFeatureTimingPeriodFraction*period),3,1)];
        passed=isfinite(shape.Comparison.Difference) & abs(shape.Comparison.Difference)<=limits;
        decayResolved=measured(5)<1 && shape.Comparison.Fitted(5)<1;
        passed(5)=passed(5) && decayResolved;
        shape.Comparison.MaximumAbsoluteError=limits;
        shape.Comparison.Passed=passed;
        failed=shape.Comparison(~passed,:);
        if ~all(passed), disp(failed); end
        assert(all(passed),'SystemDynamics:StepShapeMismatch', ...
            'Step shape mismatch in %s. Feature amplitudes use steady-step displacement; timing uses the measured period. Inspect measured/fitted shape comparison.', ...
            strjoin(failed.Feature,', '));
        end

        function diagnostics=shape_diagnostics(time,output,fitted,stepStart,initial,final,noiseMultiplier)
        % Prominence is a noise heuristic, not a statistical confidence bound.
        scale=final-initial;
        baseline=output(time<stepStart);
        tail=output(max(1,round(.9*numel(output))):end);
        noise=max([1.4826*mad(baseline,1),1.4826*mad(tail,1), ...
            sqrt(eps)*max(abs(output))]);
        threshold=noiseMultiplier*noise/abs(scale);
        active=time>=stepStart;
        measured=SopdtStepResponseFitter.extrema(time(active)-stepStart, ...
            (output(active)-initial)/scale,threshold);
        simulated=SopdtStepResponseFitter.extrema(time(active)-stepStart, ...
            (fitted(active)-initial)/scale,threshold);
        measuredValues=SopdtStepResponseFitter.shape_values(measured);
        fittedValues=SopdtStepResponseFitter.shape_values(simulated);
        names=["FirstOvershoot";"FirstRebound";"SecondOvershoot";"PeriodSeconds";"SameSideDecayRatio"; ...
            "FirstOvershootTimeSeconds";"FirstReboundTimeSeconds";"SecondOvershootTimeSeconds"];
        comparison=table(names,measuredValues,fittedValues,fittedValues-measuredValues, ...
            'VariableNames',{'Feature','Measured','Fitted','Difference'});
        diagnostics=struct('MeasuredResolved',height(measured)>=3, ...
            'FittedResolved',height(simulated)>=3,'NoiseSigma',noise, ...
            'NormalizedProminenceThreshold',threshold,'NoiseSigmaMultiplier',noiseMultiplier, ...
            'MeasuredExtrema',measured,'FittedExtrema',simulated,'Comparison',comparison);
        end
    end

    methods (Static, Access = private)
        function features=extrema(time,response,threshold)
        [~,high,~,highProminence]=findpeaks(response,'MinPeakProminence',threshold);
        [~,low,~,lowProminence]=findpeaks(-response,'MinPeakProminence',threshold);
        indices=[high;low];
        prominence=[highProminence;lowProminence];
        direction=[ones(size(high));-ones(size(low))];
        [indices,order]=sort(indices);
        direction=direction(order);
        prominence=prominence(order);
        retained=zeros(0,1);
        for index=1:numel(indices)
            value=response(indices(index))-1;
            if direction(index)*value<=threshold, continue; end
            if isempty(retained)
                if direction(index)<0, continue; end
                retained=index;
            elseif direction(index)==direction(retained(end))
                previous=retained(end);
                if abs(value)>abs(response(indices(previous))-1), retained(end)=index; end
            else
                retained(end+1,1)=index; %#ok<AGROW>
            end
        end
        indices=indices(retained);
        features=table(time(indices),response(indices)-1,prominence(retained), ...
            'VariableNames',{'TimeAfterStepSeconds','SignedAmplitude','Prominence'});
        end

        function values=shape_values(features)
        values=nan(8,1);
        count=min(3,height(features));
        values(1:count)=abs(features.SignedAmplitude(1:count));
        values(6:5+count)=features.TimeAfterStepSeconds(1:count);
        if count==3
            values(4)=features.TimeAfterStepSeconds(3)-features.TimeAfterStepSeconds(1);
            values(5)=values(3)/values(1);
        end
        end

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
