classdef StepResponseAnalysis
    % Shared time-domain step analysis and fitting policy; no plant linearization.
    properties (Constant)
        ConfidenceLevel = .95
        SteadyWindowStartFraction = .90
    end
    methods (Static)
        function indices = steady_window_indices(sampleCount)
        first = max(1, round(StepResponseAnalysis.SteadyWindowStartFraction * sampleCount));
        indices = first:sampleCount;
        end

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
        tail=output(StepResponseAnalysis.steady_window_indices(numel(output)));
        noise=max([signals.robust_standard_deviation(baseline(:), 1),signals.robust_standard_deviation(tail(:), 1), ...
            sqrt(eps)*max(abs(output))]);
        threshold=noiseMultiplier*noise/abs(scale);
        active=time>=stepStart;
        measured=StepResponseAnalysis.extrema(time(active)-stepStart, ...
            (output(active)-initial)/scale,threshold);
        simulated=StepResponseAnalysis.extrema(time(active)-stepStart, ...
            (fitted(active)-initial)/scale,threshold);
        measuredValues=StepResponseAnalysis.shape_values(measured);
        fittedValues=StepResponseAnalysis.shape_values(simulated);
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
    methods (Static, Access=private)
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

    end
end
