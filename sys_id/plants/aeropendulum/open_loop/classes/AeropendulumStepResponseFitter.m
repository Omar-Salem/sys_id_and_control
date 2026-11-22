classdef AeropendulumStepResponseFitter
    % Second-order arm mechanics in series with actuator lag and input delay.
    properties (Constant, Access=private)
        MinimumTimeScaleSamples = 3
        MinimumDecayCoverage = .5
    end
    properties (Access=private)
        Config
    end
    methods
        function obj=AeropendulumStepResponseFitter(cfg)
        obj.Config=cfg;
        end

        function result=run(obj,rawRun,commandDelta,stepStart,stepDuration,sampleTime)
        settings=obj.Config.validation.stepResponse;
        t=signals.RunData.elapsed_time_seconds(rawRun.t);
        output=double(signals.RunData.primary_output(rawRun));
        baseline=t<stepStart;
        assert(any(baseline),'SystemDynamics:MissingBaselineWindow','A pre-step baseline is required.');
        initial=mean(output(baseline));
        final=mean(output(max(1,round(.9*numel(output))):end));
        displacement=final-initial;
        % Acquisition owns settling checks; the baseline may be powered.
        noiseSigma=1.4826*mad(output(baseline),1);
        noiseThreshold=max(sqrt(eps)*max([1;abs(output(baseline))]), ...
            obj.Config.validation.movementDiscovery.minimumResponseToNoiseRatio*noiseSigma);
        assert(abs(displacement)>noiseThreshold,'SystemDynamics:StepResponseTooSmall', ...
            'No resolved steady response above the filtered baseline noise.');
        minimumTimeScale=obj.MinimumTimeScaleSamples*sampleTime;
        maximumDelay=stepDuration-2*pi*minimumTimeScale;
        assert(maximumDelay>0,'AeropendulumDynamics:UnresolvedFitWindow','Capture is too short to resolve the arm dynamics.');
        input=double(t>=stepStart);
        data=iddata((output-initial)/displacement,input,sampleTime);
        data.InterSample='zoh';
        model=idproc('P3DU');
        model.Structure.Zeta.Minimum=.001;
        model.Structure.Zeta.Maximum=1-eps;
        model.Structure.Tw.Minimum=minimumTimeScale;
        model.Structure.Tw.Maximum=stepDuration/(2*pi);
        model.Structure.Tp3.Minimum=minimumTimeScale;
        model.Structure.Td.Maximum=maximumDelay;
        options=procestOptions('Display','off','Focus','simulation','InitialCondition','zero', ...
            'InputOffset',0,'OutputOffset',0,'DisturbanceModel','none');
        model=procest(data,model,options);
        fitted=initial+displacement*lsim(tf(model),input,(0:numel(t)-1)'*sampleTime,'zoh');
        residual=output-fitted;
        metrics=[model.Kp;model.Td;max(model.Tw/model.Zeta,model.Tp3);bandwidth(model)/(2*pi)];
        gainScale=displacement/commandDelta;
        metrics(1)=metrics(1)*gainScale;
        post=t>=stepStart;
        firstPeriod=post & t<=stepStart+model.Td+2*pi*model.Tw;
        windows={post,firstPeriod};rSquared=zeros(1,2);normalizedRmse=zeros(1,2);
        for index=1:numel(windows)
            measured=output(windows{index});errors=residual(windows{index});
            rSquared(index)=1-sum(errors.^2)/max(sum((measured-mean(measured)).^2),eps);
            normalizedRmse(index)=sqrt(mean(errors.^2))/abs(displacement);
        end
        assert(min(model.Tw,model.Tp3)>minimumTimeScale*(1+sqrt(eps)), ...
            'AeropendulumDynamics:UnderSampledFit','A fitted time scale reached the sampling-resolution bound.');
        periodCoverage=(stepDuration-model.Td)/(2*pi*model.Tw);
        decayCoverage=(stepDuration-model.Td)/metrics(3);
        assert(periodCoverage>1+sqrt(eps) && decayCoverage>=obj.MinimumDecayCoverage, ...
            'AeropendulumDynamics:UnresolvedFitWindow','Capture does not resolve the fitted oscillation and decay.');
        assert(all(rSquared>=settings.minimumRSquared) && all(normalizedRmse<=settings.maximumNormalizedRmse), ...
            'AeropendulumDynamics:PoorFit', ...
            'Powered-step fit rejected: post-step R^2 %.3f, NRMSE %.3f; first-period R^2 %.3f, NRMSE %.3f.', ...
            rSquared(1),normalizedRmse(1),rSquared(2),normalizedRmse(2));
        shape=SopdtStepResponseFitter.shape_diagnostics(t,output,fitted,stepStart,initial,final,settings.featureNoiseSigmaMultiplier);
        shape=SopdtStepResponseFitter.validate_shape(shape,settings,sampleTime);
        [model,metricErrors]=AeropendulumStepResponseFitter.physical_uncertainty(model,gainScale);
        lower=metrics-1.95996398454005*metricErrors;
        upper=metrics+1.95996398454005*metricErrors;
        lower(2:4)=max(lower(2:4),0);
        info=stepinfo(model);
        resolution=sqrt(eps)*max([abs(output);1]);
        quality=struct('ResponseMagnitude',abs(displacement),'BaselineNoiseSigma',noiseSigma, ...
            'BaselineNoiseResolution',resolution,'ResponseSnr',abs(displacement)/max(noiseSigma,resolution), ...
            'TauSampleCount',metrics(3)/sampleTime,'TauCoverage',decayCoverage,'NaturalPeriodCoverage',periodCoverage, ...
            'RSquared',rSquared(1),'NormalizedRmse',normalizedRmse(1), ...
            'FirstPeriodRSquared',rSquared(2),'FirstPeriodNormalizedRmse',normalizedRmse(2));
        limits=struct('MinimumTauSamples',obj.MinimumTimeScaleSamples,'MinimumTauCoverage',obj.MinimumDecayCoverage, ...
            'MinimumTau',minimumTimeScale,'MaximumInputDelay',maximumDelay,'ResponseWindow',stepDuration, ...
            'MinimumRSquared',settings.minimumRSquared,'MaximumNormalizedRmse',settings.maximumNormalizedRmse);
        result=struct('ModelName','Second-order arm with actuator lag and delay','Model',model, ...
            'Gain',metrics(1),'InputDelay',metrics(2),'Tau',metrics(3),'SettlingTime',info.SettlingTime, ...
            'BandwidthHz',metrics(4),'NaturalFrequencyRadPerSecond',1/model.Tw,'DampingRatio',model.Zeta, ...
            'ActuatorTimeConstant',model.Tp3,'GainLowerConfidence',lower(1),'GainUpperConfidence',upper(1), ...
            'InputDelayLowerConfidence',lower(2),'InputDelayUpperConfidence',upper(2), ...
            'TauLowerConfidence',lower(3),'TauUpperConfidence',upper(3), ...
            'BandwidthLowerConfidenceHz',lower(4),'BandwidthUpperConfidenceHz',upper(4),'ConfidenceLevel',.95, ...
            'TimeSeconds',t,'Output',output,'FittedOutput',fitted,'Residual',residual, ...
            'YInitial',initial,'YFinal',final,'YDelta',displacement,'FitQuality',quality,'FitLimits',limits,'ShapeDiagnostics',shape);
        end
    end
    methods (Static, Access=private)
        function [model,errors]=physical_uncertainty(model,gainScale)
        % Native P3DU parameter order: Kp, Tw, Zeta, Tp3, Td.
        scales=[gainScale;1;1;1;1];
        model=translatecov(@(value) setpvec(value,getpvec(value).*scales),model);
        factors=getcov(model,'factors');
        count=nnz(factors.Free);
        assert(numel(factors.Free)==5 && count>0 && ...
            isequal(size(factors.R),[count count]) && isequal(size(factors.T),[count count]) && ...
            all(isfinite([factors.R(:);factors.T(:)])) && rank(factors.R)==count, ...
            'AeropendulumDynamics:UncertainFit','The capture does not identify the fitted parameter uncertainty.');
        parameters=getpvec(model);gradient=zeros(4,5);gradient(1,1)=1;gradient(2,5)=1;
        if model.Tw/model.Zeta>=model.Tp3
            gradient(3,2:3)=[1/model.Zeta,-model.Tw/model.Zeta^2];
        else
            gradient(3,4)=1;
        end
        names=["Tw","Zeta","Tp3"];
        for index=2:4
            delta=eps^(1/3)*max(abs(parameters(index)),1);
            bounds=model.Structure.(names(index-1));
            low=parameters;high=parameters;
            low(index)=max(parameters(index)-delta,bounds.Minimum);
            high(index)=min(parameters(index)+delta,bounds.Maximum);
            gradient(4,index)=(bandwidth(setpvec(model,high))-bandwidth(setpvec(model,low)))/ ...
                (2*pi*(high(index)-low(index)));
        end
        factor=(gradient(:,factors.Free)*factors.T)/factors.R;
        errors=sqrt(sum(factor.^2,2));
        assert(all(isfinite(errors)),'AeropendulumDynamics:UncertainFit','Fitted metric uncertainty is not finite.');
        end
    end
end
