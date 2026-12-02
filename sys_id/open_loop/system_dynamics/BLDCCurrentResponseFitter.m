classdef BLDCCurrentResponseFitter
    % Fit the BLDC startup surge and slower settled-current response together.
    properties (Constant, Access=private)
        MinimumTimeScaleSamples = 3
        ConfidenceLevel = 0.95
        MinimumRSquared = 0.70
        MaximumNormalizedRmse = 0.35
    end
    methods
        function result = run(obj,dataset)
        raw=dataset.RawRun;
        time=signals.RunData.elapsed_time_seconds(raw.t);
        output=signals.RunData.primary_output(raw);
        stepStart=dataset.InputTiming.StepStartTimeSeconds;
        sampleTime=dataset.SampleTimeSeconds;
        baseline=time<stepStart;
        tail=StepResponseAnalysis.steady_window_indices(numel(output));
        assert(any(baseline),'SystemDynamics:MissingBaselineWindow', ...
            'BLDC current fit needs a pre-step baseline.');
        initial=mean(output(baseline));
        final=mean(output(tail));
        delta=final-initial;
        baselineNoise=signals.robust_standard_deviation(output(baseline),1);
        responseMagnitude=abs(delta);
        assert(responseMagnitude>5*baselineNoise,'SystemDynamics:StepResponseTooSmall', ...
            'Settled current response is not resolved above baseline noise.');

        postStep=time>=stepStart;
        elapsed=time(postStep)-stepStart;
        observed=(output(postStep)-initial)/delta;
        peak=max(observed);
        assert(peak>1,'SystemDynamics:NoCurrentSurge', ...
            'The measured BLDC current response has no resolved startup surge.');
        dt=sampleTime;
        slowStart=min(max(dataset.InputTiming.StepDurationSeconds/5, ...
            obj.MinimumTimeScaleSamples*dt),dataset.InputTiming.StepDurationSeconds);
        surgeStart=min(max(peakTime(elapsed,observed), ...
            obj.MinimumTimeScaleSamples*dt),slowStart/2);
        overshoot=max(peak-1,0);
        parameters=[1;overshoot;slowStart;surgeStart];
        lower=[0;0;obj.MinimumTimeScaleSamples*dt;obj.MinimumTimeScaleSamples*dt/2];
        upper=[2;max(2*peak,2);dataset.InputTiming.StepDurationSeconds;slowStart/2];
        upper(4)=max(upper(4),lower(4));
        options=optimoptions('lsqcurvefit','Display','off');
        [parameters,~,residual,~,~,~,jacobian]=lsqcurvefit( ...
            @BLDCCurrentResponseFitter.response,parameters,elapsed,observed,lower,upper,options);
        normalizedFit=BLDCCurrentResponseFitter.response(parameters,elapsed);
        fitted=initial+delta*[zeros(nnz(~postStep),1);normalizedFit];
        fitted(postStep)=initial+delta*normalizedFit;
        residualAll=output-fitted;
        rmse=sqrt(mean(residualAll.^2));
        rSquared=1-sum(residualAll.^2)/max(sum((output-mean(output)).^2),eps);
        tau=parameters(3)+parameters(4);
        dof=numel(residual)-numel(parameters);
        jacobian=full(jacobian);
        assert(dof>0 && rank(jacobian)==numel(parameters), ...
            'SystemDynamics:UncertainCurrentFit', ...
            'BLDC surge and settled time scales are not separately identifiable.');
        covariance=(residual.'*residual/dof)*pinv(jacobian.'*jacobian);
        standardErrors=sqrt(max(diag(covariance),0));
        critical=tinv((1+obj.ConfidenceLevel)/2,dof);
        tauError=critical*sqrt(max(covariance(3,3)+covariance(4,4)+ ...
            2*covariance(3,4),0));
        tauLower=tau-tauError;
        assert(tauLower>0,'SystemDynamics:UncertainCurrentFit', ...
            'The settled-current time-constant confidence interval includes zero.');
        outsideSettlingBand=find(abs(normalizedFit-1)>0.02,1,'last');
        settlingIndex=1;
        if ~isempty(outsideSettlingBand)
            settlingIndex=outsideSettlingBand+1;
        end
        assert(settlingIndex<=numel(elapsed),'SystemDynamics:UnsettledCurrentFit', ...
            'The measured capture does not resolve settled-current settling time.');
        settlingTime=elapsed(settlingIndex);
        riseStart=find(normalizedFit>=0.1,1,'first');
        riseEnd=find(normalizedFit>=0.9,1,'first');
        assert(~isempty(riseStart) && ~isempty(riseEnd),'SystemDynamics:UnresolvedCurrentRise', ...
            'The measured current rise does not resolve its 10%% and 90%% markers.');
        riseTime=elapsed(riseEnd)-elapsed(riseStart);
        fitQuality=struct('ResponseMagnitude',responseMagnitude, ...
            'BaselineNoiseSigma',baselineNoise,'ResponseSnr',responseMagnitude/max(baselineNoise,eps), ...
            'TauSampleCount',tau/dt,'TauCoverage',dataset.InputTiming.StepDurationSeconds/tau, ...
            'RSquared',rSquared,'NormalizedRmse',rmse/max(responseMagnitude,eps));
        assert(fitQuality.RSquared>=obj.MinimumRSquared && ...
            fitQuality.NormalizedRmse<=obj.MaximumNormalizedRmse, ...
            'SystemDynamics:PoorCurrentFit', ...
            'BLDC current fit quality is insufficient: R^2 %.3f, normalized RMSE %.3f.', ...
            fitQuality.RSquared,fitQuality.NormalizedRmse);
        gain=parameters(1)*delta/dataset.CommandDelta;
        gainError=critical*standardErrors(1)*abs(delta/dataset.CommandDelta);
        bandwidth=1/(2*pi*tau);
        bandwidthLower=1/(2*pi*(tau+tauError));
        bandwidthUpper=1/(2*pi*tauLower);
        model=struct('SettledGain',parameters(1),'SurgeAmplitude',parameters(2), ...
            'SettledTimeConstantSeconds',parameters(3)+parameters(4), ...
            'SurgeTimeConstantSeconds',parameters(4));
        result=struct('ModelName','BLDC current surge and settling', ...
            'Model',model,'Gain',gain,'InputDelay',0,'Tau',tau, ...
            'SettlingTime',settlingTime,'RiseTimeSeconds',riseTime,'BandwidthHz',bandwidth, ...
            'GainLowerConfidence',gain-gainError,'GainUpperConfidence',gain+gainError, ...
            'InputDelayLowerConfidence',0,'InputDelayUpperConfidence',0, ...
            'TauLowerConfidence',tauLower,'TauUpperConfidence',tau+tauError, ...
            'BandwidthLowerConfidenceHz',bandwidthLower, ...
            'BandwidthUpperConfidenceHz',bandwidthUpper, ...
            'ConfidenceLevel',obj.ConfidenceLevel, ...
            'ConfidenceInterpretation','Local least-squares covariance for the measured surge and settling model.', ...
            'TimeSeconds',time,'Output',output,'FittedOutput',fitted, ...
            'Residual',residualAll,'YInitial',initial,'YFinal',final,'YDelta',delta, ...
            'FitQuality',fitQuality,'FitLimits',struct('MinimumTauSamples',obj.MinimumTimeScaleSamples, ...
                'ResponseWindow',dataset.InputTiming.StepDurationSeconds));
        result.BaselineCommand=dataset.BaselineCommand;
        result.StepCommand=dataset.StepCommand;
        result.CommandDelta=dataset.CommandDelta;
        result.StepStartTime=stepStart;
        result.StepDuration=dataset.InputTiming.StepDurationSeconds;
        result.TotalDuration=dataset.InputTiming.TotalDurationSeconds;
        end
    end
    methods (Static, Access=private)
        function output=response(parameters,time)
        settledTau=parameters(3)+parameters(4);
        surgeTau=parameters(4);
        output=parameters(1)*(1-exp(-time/settledTau))+ ...
            parameters(2)*(exp(-time/settledTau)-exp(-time/surgeTau));
        end
    end
end

function time=peakTime(elapsed,response)
[~,index]=max(response);
time=elapsed(index);
end
