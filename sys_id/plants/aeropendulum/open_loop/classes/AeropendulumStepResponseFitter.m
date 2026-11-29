classdef AeropendulumStepResponseFitter
    % Fit the full sine-gravity/cosine-torque recurrence, not a linear surrogate.
    properties (Constant, Access=private)
        MinimumTimeScaleSamples = 3
    end
    properties (Access=private)
        Config
        Mechanics
    end
    methods
        function obj=AeropendulumStepResponseFitter(cfg,mechanics)
        assert(mechanics.Accepted,'AeropendulumDynamics:MechanicalEvidence', ...
            'Accepted nonlinear motor-off ringdowns are required before powered fitting.');
        obj.Config=cfg;
        obj.Mechanics=mechanics;
        end

        function result=run(obj,dataset)
        rawRun=dataset.RawRun;
        commandDelta=dataset.CommandDelta;
        stepStart=dataset.InputTiming.StepStartTimeSeconds;
        stepDuration=dataset.InputTiming.StepDurationSeconds;
        dt=dataset.SampleTimeSeconds;
        settings=obj.Config.validation.stepResponse;
        t=signals.RunData.elapsed_time_seconds(rawRun.t);
        y=double(signals.RunData.primary_output(rawRun));
        baseline=t<stepStart;
        assert(any(baseline),'SystemDynamics:MissingBaselineWindow','A measured pre-step baseline is required.');
        initial=mean(y(baseline));
        final=mean(y(StepResponseAnalysis.steady_window_indices(numel(y))));
        delta=final-initial;
        noise=signals.robust_standard_deviation(reshape(y(t<stepStart),[],1), 1);
        floorValue=sqrt(eps)*max([1;abs(y)]);
        assert(abs(delta)>max(floorValue,obj.Config.validation.movementDiscovery.minimumResponseToNoiseRatio*noise), ...
            'SystemDynamics:StepResponseTooSmall','The filtered step response is not resolved above measured noise.');
        hanging=rawRun.HangingBaselineRadians;
        theta0=initial-hanging;thetaFinal=final-hanging;
        assert(max(abs([theta0 thetaFinal]))<pi/2,'AeropendulumDynamics:AngleDomain', ...
            'The nonlinear torque model requires recorded angles strictly inside +/-90 degrees.');
        gravity=obj.Mechanics.GravityPerSecondSquared;
        torque0=gravity*sin(theta0)/cos(theta0)^2;
        torqueChange=gravity*sin(thetaFinal)/cos(thetaFinal)^2-torque0;
        direction=sign(torqueChange);
        active=t>=stepStart;
        info=stepinfo((y(active)-initial)/delta,t(active)-stepStart,1);
        assert(isfinite(info.RiseTime) && info.RiseTime>0 && isfinite(info.SettlingTime), ...
            'AeropendulumDynamics:UnresolvedFitWindow','The capture must resolve rise and settling in the measured response.');
        threshold=max(settings.featureNoiseSigmaMultiplier*noise,settings.maximumFeatureAmplitudeError*abs(delta));
        onset=find(active & sign(delta)*(y-initial)>=threshold,1);
        assert(~isempty(onset),'SystemDynamics:StepResponseTooSmall','No resolved response onset was observed.');
        delays=(0:floor((t(onset)-stepStart)/dt)).';
        minTau=obj.MinimumTimeScaleSamples*dt;
        assert(stepDuration>minTau,'AeropendulumDynamics:UnresolvedFitWindow','The capture is shorter than the resolvable actuator time scale.');
        seed=[abs(torqueChange);max(minTau,info.RiseTime)];
        options=optimoptions('lsqnonlin','Display','off', ...
            'MaxIterations',obj.Config.identification.modelSelection.maximumFitIterations);
        errors=inf(size(delays));parameters=zeros(numel(delays),2);
        for index=1:numel(delays)
            delay=delays(index)*dt;
            [scale,errors(index),~,exitflag]=lsqnonlin( ...
                @(scale) residual(seed.*scale,delay),ones(2,1),[0;minTau]./seed, ...
                [Inf;stepDuration]./seed,options);
            assert(exitflag>0,'AeropendulumDynamics:FitFailed','Nonlinear step optimization did not converge.');
            parameters(index,:)=(seed.*scale).';
        end
        [sse,best]=min(errors);
        fitted=predict(parameters(best,:).',delays(best)*dt);
        shape=StepResponseAnalysis.shape_diagnostics(t,y,fitted,stepStart,initial,final,settings.featureNoiseSigmaMultiplier);
        shape=StepResponseAnalysis.validate_shape(shape,settings,dt);
        metrics=stepinfo((fitted(active)-initial)/delta,t(active)-stepStart,1);
        assert(parameters(best,2)>minTau*(1+sqrt(eps)), ...
            'AeropendulumDynamics:UnderSampledFit','The actuator time scale reached the sampling-resolution bound.');
        assert(isfinite(metrics.SettlingTime) && metrics.SettlingTime>0 && metrics.RiseTime>0, ...
            'AeropendulumDynamics:UnresolvedFitWindow','The fitted nonlinear response has unresolved timing.');
        period=shape.Comparison.Measured(4);
        firstPeriod=active & t<=stepStart+delays(best)*dt+period;
        windows={active,firstPeriod};rSquared=zeros(1,2);nrmse=zeros(1,2);
        for index=1:numel(windows)
            selected=windows{index};error=y(selected)-fitted(selected);
            rSquared(index)=1-sum(error.^2)/sum((y(selected)-mean(y(selected))).^2);
            nrmse(index)=sqrt(mean(error.^2))/abs(delta);
        end
        assert(all(rSquared>=settings.minimumRSquared) && all(nrmse<=settings.maximumNormalizedRmse), ...
            'AeropendulumDynamics:PoorFit', ...
            'Nonlinear step fit rejected: post-step R^2 %.3f, NRMSE %.3f; first-period R^2 %.3f, NRMSE %.3f.', ...
            rSquared(1),nrmse(1),rSquared(2),nrmse(2));
        % Profile the discrete delay using full nonlinear refits, without an LTI model.
        degrees=numel(y)-numel(seed);
        limit=sse*(1+finv(StepResponseAnalysis.ConfidenceLevel,1,degrees)/degrees);
        accepted=errors<=limit;
        delayBounds=[min(delays(accepted)),max(delays(accepted))]*dt;
        profileIndices=find(accepted);
        timing=zeros(numel(profileIndices),2);
        for index=1:numel(profileIndices)
            candidate=profileIndices(index);
            response=predict(parameters(candidate,:).',delays(candidate)*dt);
            summary=stepinfo((response(active)-initial)/delta,t(active)-stepStart,1);
            timing(index,:)=[summary.SettlingTime,1/summary.RiseTime];
        end
        assert(all(isfinite(timing),'all') && all(timing>0,'all'), ...
            'AeropendulumDynamics:UnresolvedFitWindow','Accepted delay profiles must resolve response timing.');
        referenceFrequency=1/metrics.RiseTime;
        result=struct('ModelName','Nonlinear sine-gravity arm with actuator lag', ...
            'Model',struct('Mechanics',obj.Mechanics,'TorqueChange',direction*parameters(best,1), ...
                'ActuatorTimeConstant',parameters(best,2),'InputDelay',delays(best)*dt), ...
            'Gain',delta/commandDelta,'InputDelay',delays(best)*dt, ...
            'InputDelayLowerConfidence',delayBounds(1),'InputDelayUpperConfidence',delayBounds(2), ...
            'ConfidenceLevel',StepResponseAnalysis.ConfidenceLevel, ...
            'ConfidenceInterpretation',"Nominal nonlinear delay-profile F threshold with per-delay fitted gain/lag; timing bounds are conditional delay-profile envelopes, not full parameter uncertainty or a stability certificate", ...
            'Tau',metrics.SettlingTime,'TauLowerConfidence',min(timing(:,1)),'TauUpperConfidence',max(timing(:,1)), ...
            'SettlingTime',metrics.SettlingTime,'RiseTimeSeconds',metrics.RiseTime, ...
            'BandwidthHz',referenceFrequency,'BandwidthLowerConfidenceHz',min(timing(:,2)), ...
            'BandwidthUpperConfidenceHz',max(timing(:,2)), ...
            'TimingInterpretation',"Tau is a conservative settling-time design scale; bandwidth fields carry inverse nonlinear rise time, not LTI frequency-response bandwidth", ...
            'ActuatorTimeConstant',parameters(best,2),'TimeSeconds',t,'Output',y,'FittedOutput',fitted, ...
            'Residual',y-fitted,'YInitial',initial,'YFinal',final,'YDelta',delta, ...
            'FitQuality',struct('ResponseSnr',abs(delta)/max(noise,floorValue),'RSquared',rSquared(1), ...
                'NormalizedRmse',nrmse(1),'FirstPeriodRSquared',rSquared(2), ...
                'FirstPeriodNormalizedRmse',nrmse(2),'TauSampleCount',metrics.SettlingTime/dt, ...
                'TauCoverage',stepDuration/metrics.SettlingTime),'ShapeDiagnostics',shape, ...
            'DelayProfile',table(delays*dt,errors,accepted,'VariableNames',{'DelaySeconds','SquaredError','Accepted'}));

        result.BaselineCommand = dataset.BaselineCommand;
        result.StepCommand = dataset.StepCommand;
        result.CommandDelta = dataset.CommandDelta;
        result.StepStartTime = dataset.InputTiming.StepStartTimeSeconds;
        result.StepDuration = dataset.InputTiming.StepDurationSeconds;
        result.TotalDuration = dataset.InputTiming.TotalDurationSeconds;

            function values=residual(parameter,delay)
                values=(predict(parameter,delay)-y)/abs(delta);
            end
            function prediction=predict(parameter,delay)
                theta=zeros(size(y));theta(1:2)=theta0;
                torque=torque0;
                retention=exp(-dt/parameter(2));
                damping=obj.Mechanics.DampingPerSecond;
                for sample=3:numel(theta)
                    forcing=double(t(sample-1)>=stepStart+delay);
                    torque=retention*torque+(1-retention)*(torque0+direction*parameter(1)*forcing);
                    previous=theta(sample-1);
                    theta(sample)=2*previous-theta(sample-2)-damping*dt*(previous-theta(sample-2)) ...
                        -gravity*dt^2*sin(previous)+dt^2*torque*cos(previous)^2;
                end
                prediction=theta+hanging;
            end
        end
    end
end
