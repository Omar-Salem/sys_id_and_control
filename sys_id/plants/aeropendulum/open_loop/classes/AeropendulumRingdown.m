classdef AeropendulumRingdown < handle
    % Guided manual releases; every command is motor-off, every decision filtered.
    properties (Constant)
        MinimumPositivePeaks = 3
        MinimumNegativePeaks = 2
    end
    properties (SetAccess=private)
        Plan
        Phase = "Baseline"
        Reason = "Leave hanging, hands off, until the baseline is ready."
        BaselineRadians = NaN
        NoiseSigmaRadians = NaN
        ReleaseIndex = NaN
        InwardIndex = NaN
    end
    properties (Access=private)
        ProcessedCount = 0
        PhaseStartSeconds = 0
        PeakAngleRadians = 0
        PeakIndex = NaN
        InwardExcursionFraction
        ReleaseExclusionCycleFraction
        MovementNoiseRatio
    end
    methods
        function obj = AeropendulumRingdown(cfg,timing)
        validateattributes(timing.CycleSeconds,{'numeric'},{'scalar','positive','finite'});
        validateattributes(timing.DecaySeconds,{'numeric'},{'scalar','positive','finite'});
        validateattributes(cfg.mcu.sampleRateHz,{'numeric'},{'scalar','positive','finite'});
        band=deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees);
        validateattributes(band,{'numeric'},{'scalar','positive','finite'});
        setup=cfg.validation.movementDiscovery.maximumRestWaitSeconds;
        validateattributes(setup,{'numeric'},{'scalar','finite','>=',AeropendulumBaselineGuard.ObservationSeconds});
        obj.Plan=struct('BandRadians',band, ...
            'CycleSeconds',timing.CycleSeconds,'DecaySeconds',timing.DecaySeconds,'MaximumSetupSeconds',setup, ...
            'SampleRateHz',cfg.mcu.sampleRateHz, ...
            'MotorOff',double(signals.ActuatorInput.lower_limit(cfg.actuators)), ...
            'MaximumSampleCount',ceil((3*setup+timing.DecaySeconds+AeropendulumBaselineGuard.ObservationSeconds)*cfg.mcu.sampleRateHz));
        obj.MovementNoiseRatio=cfg.validation.movementDiscovery.minimumResponseToNoiseRatio;
        obj.InwardExcursionFraction=cfg.validation.ringdown.inwardExcursionFraction;
        obj.ReleaseExclusionCycleFraction=cfg.validation.ringdown.releaseExclusionCycleFraction;
        validateattributes(obj.InwardExcursionFraction,{'numeric'},{'scalar','>',0,'<',1,'finite'});
        validateattributes(obj.ReleaseExclusionCycleFraction,{'numeric'},{'scalar','>',0,'<',1,'finite'});
        end

        function dynamics=discover_dynamics(obj,run)
        assert(obj.Phase=="Complete",'Ringdown:DiscoveryIncomplete','Finish the motor-off discovery release first.');
        time=signals.RunData.elapsed_time_seconds(run.t);
        output=unwrap(double(signals.RunData.primary_output(run)))-obj.BaselineRadians;
        first=obj.ReleaseIndex;
        elapsed=time(first:end)-time(first);
        decay=output(first:end);
        decay=sign(decay(1))*decay;
        prominence=max(obj.MovementNoiseRatio*obj.NoiseSigmaRadians,sqrt(eps));
        [peaks,locations]=findpeaks(decay,elapsed,'MinPeakProminence',prominence);
        positive=peaks>prominence;
        peaks=peaks(positive);locations=locations(positive);
        assert(numel(peaks)>=obj.MinimumPositivePeaks,'Ringdown:UnresolvedDiscovery', ...
            'Discovery release needs at least three resolved positive peaks. Evidence saved.');
        cycle=median(diff(locations));
        rate=median(log(peaks(1:end-1)./peaks(2:end))./diff(locations));
        assert(isfinite(cycle) && cycle>0 && isfinite(rate) && rate>0, ...
            'Ringdown:UnresolvedDiscovery','Discovery must resolve a decaying oscillation. Evidence saved.');
        dynamics=struct('CycleSeconds',cycle,'DecaySeconds',elapsed(end));
        % Replace discovery guidance values with observations before quality screening.
        obj.Plan.CycleSeconds=cycle;
        end

        function stop = observe(obj,run)
        stop=ismember(obj.Phase,["Complete","Rejected"]);
        n=numel(run.t);
        if stop || n<=obj.ProcessedCount, return; end
        time=signals.RunData.elapsed_time_seconds(run.t);
        filtered=unwrap(double(signals.RunData.primary_output(run)));
        fresh=obj.ProcessedCount+1:n;
        obj.ProcessedCount=n;
        if any(~isfinite(filtered(fresh))) || any(~isfinite(time(fresh))) || ...
                any(double(run.u(fresh,:))~=obj.Plan.MotorOff,'all') || ...
                any(diff(time)<=0)
            obj.reject("Invalid filtered measurement, timestamp or motor-off command echo.");
            stop=true; return
        end
        if isfinite(obj.BaselineRadians)
            angle=filtered-obj.BaselineRadians;
        end
        switch obj.Phase
            case "Baseline"
                if time(end)>=AeropendulumBaselineGuard.ObservationSeconds
                    values=filtered(time>=time(end)-AeropendulumBaselineGuard.ObservationSeconds);
                    [current,~,stable,~]=AeropendulumBaselineGuard.rest_status(values,NaN,obj.Plan.BandRadians);
                    if stable
                        obj.BaselineRadians=current;
                        obj.NoiseSigmaRadians=signals.robust_standard_deviation(values(:), 1);
                        obj.Phase="Position";
                        obj.PhaseStartSeconds=time(end);
                        obj.Reason="Pull near horizontal and let go gently. No hold or cue is needed; then leave untouched.";
                    end
                end
            case "Position"
                resolution=max(obj.Plan.BandRadians,obj.MovementNoiseRatio*obj.NoiseSigmaRadians);
                for index=fresh
                    if abs(angle(index))>=abs(obj.PeakAngleRadians)
                        obj.PeakAngleRadians=angle(index);
                        obj.PeakIndex=index;
                    end
                    inward=max(resolution,obj.InwardExcursionFraction*abs(obj.PeakAngleRadians));
                    if abs(obj.PeakAngleRadians)>resolution && ...
                            sign(obj.PeakAngleRadians)*angle(index)<=abs(obj.PeakAngleRadians)-inward
                        obj.ReleaseIndex=obj.PeakIndex;
                        obj.InwardIndex=index;
                        obj.Phase="Decay";
                        obj.Reason="Turning point and inward swing detected. Leave the pendulum untouched.";
                        break
                    end
                end
            case "Decay"
                first=obj.ReleaseIndex;
                summary=obj.decay_summary(time(first:end)-time(first),angle(first:end));
                if summary.Ready
                    obj.Plan.CycleSeconds=summary.CycleSeconds;
                    obj.Phase="Complete";
                    obj.Reason="Capture complete; checking release quality.";
                elseif time(end)-time(first)>=obj.Plan.DecaySeconds
                    obj.reject("Decay timeout: insufficient resolved peaks or no stable hanging reference.");
                end
        end
        if ismember(obj.Phase,["Baseline","Position"]) && ...
                time(end)-obj.PhaseStartSeconds>=obj.Plan.MaximumSetupSeconds
            obj.reject("Timed out waiting for a stable baseline or a pull-and-release.");
        end
        stop=ismember(obj.Phase,["Complete","Rejected"]);
        end

        function result = analyze(obj,run)
        result=struct('Usable',false,'Reason',obj.Reason,'Phase',obj.Phase, ...
            'BaselineRadians',obj.BaselineRadians,'OutputDirection',0, ...
            'ReleaseIndex',obj.ReleaseIndex,'InwardIndex',obj.InwardIndex,'FitStartIndex',NaN,'ReleaseAngleRadians',NaN, ...
            'PositivePeakCount',0,'NegativePeakCount',0,'ReturnShiftRadians',NaN);
        if obj.Phase~="Complete", return; end
        time=signals.RunData.elapsed_time_seconds(run.t);
        angle=unwrap(double(signals.RunData.primary_output(run)))-obj.BaselineRadians;
        first=obj.ReleaseIndex;
        elapsed=time(first:end)-time(first);
        decay=angle(first:end);
        releaseAngle=decay(1);
        summary=obj.decay_summary(elapsed,decay);
        result.Usable=summary.Ready;
        result.Reason="Capture checks passed: resolved oscillations and stable hanging return. Mechanical validation pending.";
        if ~result.Usable
            result.Reason="Insufficient resolved peaks or no stable hanging reference.";
        end
        fitStart=find(time>=time(first)+obj.ReleaseExclusionCycleFraction*obj.Plan.CycleSeconds,1);
        assert(~isempty(fitStart) && fitStart<numel(time)-2,'Ringdown:ShortFitWindow', ...
            'The decay must extend beyond the excluded release region.');
        result.FitStartIndex=max(fitStart,obj.InwardIndex);
        result.ReleaseAngleRadians=releaseAngle;
        result.OutputDirection=sign(releaseAngle);
        result.PositivePeakCount=summary.PositivePeakCount;
        result.NegativePeakCount=summary.NegativePeakCount;
        result.ReturnShiftRadians=summary.ReturnShiftRadians;
        end
    end
    methods (Access=private)
        function summary=decay_summary(obj,time,decay)
        decay=sign(decay(1))*decay;
        prominence=max(obj.MovementNoiseRatio*obj.NoiseSigmaRadians,sqrt(eps));
        separation=max(1,floor(obj.Plan.CycleSeconds*obj.Plan.SampleRateHz/2));
        summary=struct('PositivePeakCount',0,'NegativePeakCount',0, ...
            'CycleSeconds',NaN,'ReturnShiftRadians',NaN,'Ready',false);
        if numel(decay)<=separation+1, return; end
        [positive,locations]=findpeaks(decay,'MinPeakProminence',prominence,'MinPeakDistance',separation);
        negative=findpeaks(-decay,'MinPeakProminence',prominence,'MinPeakDistance',separation);
        locations=locations(positive>=prominence);
        positive=positive(positive>=prominence);
        negative=negative(negative>=prominence);
        summary.PositivePeakCount=numel(positive);
        summary.NegativePeakCount=numel(negative);
        if numel(positive)<obj.MinimumPositivePeaks || numel(negative)<obj.MinimumNegativePeaks
            return
        end
        cycle=median(diff(time(locations)));
        restSeconds=AeropendulumBaselineGuard.ObservationSeconds;
        if time(end)<restSeconds, return; end
        tail=decay(time>=time(end)-restSeconds);
        summary.CycleSeconds=cycle;
        [summary.ReturnShiftRadians,~,stable,atBaseline]=AeropendulumBaselineGuard.rest_status( ...
            tail,0,obj.Plan.BandRadians);
        summary.Ready=stable && atBaseline;
        end

        function reject(obj,reason)
        obj.Phase="Rejected";
        obj.Reason=reason;
        end
    end
    methods (Static)
        function timing=timing(~,dynamics)
        validateattributes(dynamics.CycleSeconds,{'numeric'},{'scalar','positive','finite'});
        validateattributes(dynamics.DecaySeconds,{'numeric'},{'scalar','positive','finite'});
        timing=struct('CycleSeconds',dynamics.CycleSeconds, ...
            'DecaySeconds',max(dynamics.DecaySeconds,AeropendulumRingdown.MinimumPositivePeaks*dynamics.CycleSeconds));
        end

        function mechanics=fit_mechanics(cfg,trials)
        % Fit full sine-gravity dynamics without a small-angle surrogate. Held-out releases
        % provide only their first two measured states, never fitted parameters.
        roles=string({trials.Role});
        training=find(roles=="training");
        heldOut=find(roles=="held-out");
        assert(~isempty(training),'Ringdown:MissingTraining', ...
            'Mechanical identification needs at least one training release.');
        records=cell(numel(trials),1);
        designs=cell(numel(training),1);
        responses=cell(numel(training),1);
        dt=1/cfg.mcu.sampleRateHz;
        off=double(signals.ActuatorInput.lower_limit(cfg.actuators));
        protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        for index=1:numel(trials)
            saved=load(trials(index).Path,'rawRun','result','cfg');
            assert(saved.result.Usable && isequaln(saved.cfg.outputs,cfg.outputs) && ...
                isequaln(saved.cfg.measurementFilter,cfg.measurementFilter) && ...
                saved.cfg.mcu.sampleRateHz==cfg.mcu.sampleRateHz, ...
                'Ringdown:MechanicalContract','Use accepted releases with the current measurement contract.');
            raw=saved.rawRun;
            acquisition.RunValidator.validate_acquisition(raw,raw.u,protocol,cfg.mcu.sampleRateHz,'ringdown mechanics');
            assert(all(double(raw.u(:,1))==off),'Ringdown:PoweredCapture', ...
                'Mechanical identification requires motor-off echoes throughout.');
            first=saved.result.FitStartIndex;
            output=unwrap(double(signals.RunData.primary_output(raw)));
            angle=output(first:end)-saved.result.BaselineRadians;
            validateattributes(angle,{'numeric'},{'vector','finite','nonempty'});
            assert(numel(angle)>=4,'Ringdown:ShortDecay','A complete decay is required.');
            records{index}=angle(:);
        end
        for index=1:numel(training)
            y=records{training(index)};
            designs{index}=[-dt*diff(y(1:end-1)), -dt^2*sin(y(2:end-1))];
            responses{index}=y(3:end)-2*y(2:end-1)+y(1:end-2);
        end
        design=vertcat(designs{:});
        assert(rank(design)==2,'Ringdown:UnidentifiableMechanics', ...
            'The training releases do not distinguish damping from gravity.');
        seed=lsqnonneg(design,vertcat(responses{:}));
        assert(all(seed>0),'Ringdown:UnresolvedMechanics', ...
            'Training releases must resolve positive sampled gravity and damping.');
        options=optimoptions('lsqnonlin','Display','off', ...
            'MaxIterations',cfg.identification.modelSelection.maximumFitIterations);
        [scale,~,~,exitflag]=lsqnonlin(@residual,ones(2,1),zeros(2,1),inf(2,1),options);
        parameters=seed.*scale;
        assert(exitflag>0 && all(isfinite(parameters)) && parameters(1)>=0 && parameters(2)>0, ...
            'Ringdown:MechanicalFitFailed','Mechanical fit did not converge to physical parameters.');
        predictions=cell(numel(records),1);
        errors=zeros(numel(records),1);
        for index=1:numel(records)
            y=records{index};
            [predictions{index},errors(index)]=AeropendulumRingdown.predict_decay(y,dt,parameters);
        end
        limit=cfg.validation.ringdown.maximumNormalizedRmse;
        validateattributes(limit,{'numeric'},{'scalar','positive','finite','<',1});
        mechanics=struct('DampingPerSecond',parameters(1), ...
            'GravityPerSecondSquared',parameters(2),'SampleTimeSeconds',dt, ...
            'NormalizedRmseByTrial',errors,'PredictedAnglesRadians',{predictions}, ...
            'TrainingTrials',training,'HeldOutTrials',heldOut,'Trials',trials, ...
            'MaximumNormalizedRmse',limit,'Accepted',all(errors<=limit), ...
            'PassiveStability',struct('Method',"Nonlinear energy and LaSalle invariance", ...
                'LyapunovFunction',"0.5*omega^2 + g*(1-cos(theta))", ...
                'Derivative',"-d*omega^2",'EnergyUpperBound',2*parameters(2), ...
                'AngleDomainRadians',[-pi pi],'AsymptoticStabilityCertified',parameters(1)>0, ...
                'Assumptions',"Unforced fitted ODE, fixed d>0 and g>0, abs(theta)<pi and energy<2*g", ...
                'Scope',"Fitted passive ODE only; not the powered NLARX, measurement-fusion states or a controller"), ...
            'Interpretation',"Filtered sampled motor-off gravity/inertia and viscous-damping/inertia ratios; " + ...
                "not separate inertia, mgl, friction or powered aerodynamic damping estimates.");

            function values=residual(scale)
                residuals=cell(numel(training),1);
                for trialIndex=1:numel(training)
                    y=records{training(trialIndex)};
                    prediction=AeropendulumRingdown.predict_decay(y,dt,seed.*scale);
                    residuals{trialIndex}=(prediction(3:end)-y(3:end))/ ...
                        norm(y(3:end)-mean(y(3:end)));
                end
                values=vertcat(residuals{:});
            end
        end

        function plot_capture(raw,baseline,result,path)
        time=signals.RunData.elapsed_time_seconds(raw.t);
        angle=rad2deg(unwrap(double(signals.RunData.primary_output(raw)))-baseline);
        window=figure('Name','Motor-off ringdown','NumberTitle','off');
        axesHandle=axes(window);
        plot(axesHandle,time,angle,'DisplayName','Filtered angle');hold(axesHandle,'on');
        grid(axesHandle,'on');
        ylim(axesHandle,[-90 90]);
        xlabel(axesHandle,'Seconds');ylabel(axesHandle,'Angle from hanging (degrees)');
        title(axesHandle,result.Reason,'Interpreter','none');
        if isfinite(result.ReleaseIndex)
            plot(axesHandle,time(result.ReleaseIndex),angle(result.ReleaseIndex),'o', ...
                'DisplayName','Detected turning point');
        end
        if isfinite(result.FitStartIndex)
            xline(axesHandle,time(result.FitStartIndex),'--','Fitting begins','HandleVisibility','off');
        end
        legend(axesHandle,'show','Location','best');
        exportgraphics(axesHandle,path);
        end

        function [trials,mechanics]=run(cfg,protocol,outputDirectory,readRun,requestRepeat)
        cachePath=fullfile(outputDirectory,'aeropendulum_ringdown_results.mat');
        if isfile(cachePath)
            saved=load(cachePath,'ringdownTrials','mechanics','contract');
            if isequaln(saved.contract,AeropendulumRingdown.results_contract(cfg)) && saved.mechanics.Accepted
                trials=saved.ringdownTrials;
                mechanics=saved.mechanics;
                fprintf('Reusing validated motor-off ringdowns: %s\n',cachePath);
                return
            end
            fprintf('Saved ringdown contract changed; acquiring new motor-off releases.\n');
        end
        count=cfg.validation.ringdown.trialCount;
        validateattributes(count,{'numeric'},{'scalar','integer','>=',2,'finite'});
        trials=repmat(struct('Path',"",'Role',""),count,1);
        session=string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
        fprintf('Motor-off ringdowns: after baseline, pull near horizontal and let go gently, then leave untouched.\n');
        trial=1;
        attempt=0;
        while trial<=count
            attempt=attempt+1;
            if trial==1
                timing=struct('CycleSeconds',cfg.validation.ringdown.discoveryWindowSeconds, ...
                    'DecaySeconds',cfg.validation.movementDiscovery.maximumRestWaitSeconds);
                dynamics=struct();
            else
                timing=AeropendulumRingdown.timing(cfg,dynamics);
            end
            capture=AeropendulumRingdown(cfg,timing);
            plan=capture.Plan;
            role="training";
            if trial==count, role="held-out"; end
            path=fullfile(outputDirectory,"aeropendulum_guided_ringdown_"+session+"_"+trial+"_attempt_"+attempt+".mat");
            save(path,'cfg','dynamics','plan','trial','role','attempt');
            fprintf('Trial %d/%d (%s), attempt %d: release gently from near horizontal.\n',trial,count,role,attempt);
            result=[];
            try
                rawRun=AeropendulumRingdown.guided_capture(cfg,protocol,capture,readRun);
                save(path,'rawRun','-append');
                if trial==1 && capture.Phase=="Complete"
                    dynamics=capture.discover_dynamics(rawRun);
                    plan=capture.Plan;
                    save(path,'dynamics','plan','-append');
                end
                if capture.Phase=="Complete"
                    acquisition.RunValidator.validate_acquisition(rawRun,rawRun.requestedInput,protocol, ...
                        cfg.mcu.sampleRateHz,'guided motor-off ringdown');
                end
                result=capture.analyze(rawRun);
                save(path,'result','-append');
                assert(result.Usable,'Ringdown:UnusableTrial','Capture checks failed: %s',result.Reason);
                candidateTrials=[trials(1:trial-1);struct('Path',string(path),'Role',role)];
                if role=="training"
                    candidateMechanics=AeropendulumRingdown.fit_mechanics(cfg,candidateTrials);
                else
                    % Freeze the accepted training parameters for held-out validation.
                    candidateMechanics=mechanics;
                    y=unwrap(double(signals.RunData.primary_output(rawRun)))-result.BaselineRadians;
                    y=y(result.FitStartIndex:end);
                    parameters=[mechanics.DampingPerSecond;mechanics.GravityPerSecondSquared];
                    [prediction,error]=AeropendulumRingdown.predict_decay(y,mechanics.SampleTimeSeconds,parameters);
                    candidateMechanics.PredictedAnglesRadians{trial,1}=prediction;
                    candidateMechanics.NormalizedRmseByTrial(trial,1)=error;
                    candidateMechanics.HeldOutTrials=trial;
                    candidateMechanics.Trials=candidateTrials;
                    candidateMechanics.Accepted=all(candidateMechanics.NormalizedRmseByTrial<=mechanics.MaximumNormalizedRmse);
                end
                save(path,'candidateMechanics','-append');
                fprintf('Trial %d decay NRMSE %.3f; limit %.3f.\n',trial, ...
                    candidateMechanics.NormalizedRmseByTrial(trial),candidateMechanics.MaximumNormalizedRmse);
                failed=find(~isfinite(candidateMechanics.NormalizedRmseByTrial) | ...
                    candidateMechanics.NormalizedRmseByTrial>candidateMechanics.MaximumNormalizedRmse);
                assert(candidateMechanics.Accepted,'Ringdown:MechanicalValidationFailed', ...
                    'Mechanical validation failed for trial(s) %s: NRMSE %s; limit %.3f.', ...
                    strjoin(string(failed),', '),strjoin(compose('%.3f',candidateMechanics.NormalizedRmseByTrial(failed)),', '), ...
                    candidateMechanics.MaximumNormalizedRmse);
                result.Reason="Capture and mechanical validation PASSED.";
                save(path,'result','-append');
                AeropendulumRingdown.plot_capture(rawRun,capture.BaselineRadians,result,replace(path,'.mat','.png'));
            catch trialError
                failure=struct('Identifier',trialError.identifier,'Message',trialError.message);
                save(path,'failure','-append');
                if ~isempty(result)
                    result.Reason="Trial FAILED: "+string(trialError.message);
                    save(path,'result','-append');
                    AeropendulumRingdown.plot_capture(rawRun,capture.BaselineRadians,result,replace(path,'.mat','.png'));
                end
                fprintf('Trial %d FAILED: %s\nEvidence saved: %s\n',trial,trialError.message,path);
                answer="";
                while ~ismember(answer,["r","q"])
                    answer=lower(strtrim(string(requestRepeat(sprintf('Repeat trial %d? [r] repeat / [q] quit: ',trial)))));
                end
                assert(answer=="r",'Ringdown:Cancelled','Ringdown stopped by user; all attempt files retained.');
                continue
            end
            mechanics=candidateMechanics;
            trials(trial)=candidateTrials(end);
            fprintf('Trial %d PASSED capture and mechanical validation. Saved %s\n',trial,path);
            trial=trial+1;
            attempt=0;
        end
        AeropendulumRingdown.save_results(cfg,trials,mechanics,outputDirectory);
        end

        function save_results(cfg,ringdownTrials,mechanics,outputDirectory)
        assert(mechanics.Accepted && ...
            all(mechanics.NormalizedRmseByTrial<=cfg.validation.ringdown.maximumNormalizedRmse) && ...
            numel(ringdownTrials)==cfg.validation.ringdown.trialCount && ...
            ~isempty(mechanics.HeldOutTrials), ...
            'Ringdown:UnvalidatedResults','Only fully validated training and held-out results can be reused.');
        contract=AeropendulumRingdown.results_contract(cfg);
        path=fullfile(outputDirectory,'aeropendulum_ringdown_results.mat');
        save(path,'ringdownTrials','mechanics','contract');
        fprintf('Saved validated motor-off ringdowns: %s\n',path);
        end

    end
    methods (Static, Access=private)
        function contract=results_contract(cfg)
        root=fileparts(fileparts(fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))))));
        ringdown=cfg.validation.ringdown;
        ringdownSettings=struct( ...
            'trialCount',ringdown.trialCount, ...
            'discoveryWindowSeconds',ringdown.discoveryWindowSeconds, ...
            'inwardExcursionFraction',ringdown.inwardExcursionFraction, ...
            'releaseExclusionCycleFraction',ringdown.releaseExclusionCycleFraction, ...
            'maximumNormalizedRmse',ringdown.maximumNormalizedRmse);
        contract=struct('Outputs',cfg.outputs, ...
            'SampleRateHz',cfg.mcu.sampleRateHz,'MotorOffCommand',signals.ActuatorInput.lower_limit(cfg.actuators), ...
            'Ringdown',ringdownSettings, ...
            'AnalysisSource',fileread(mfilename('fullpath')+".m"), ...
            'SensorSource',fileread(fullfile(root,'firmware','sensors','bmi160','src','Bmi160AngleSensor.cpp')));
        end
        function [prediction,error]=predict_decay(angle,dt,parameters)
        time=(0:numel(angle)-2)'*dt;
        initial=[angle(2);(angle(2)-angle(1))/dt];
        [~,state]=ode45(@(~,x)[x(2);-parameters(1)*x(2)-parameters(2)*sin(x(1))],time,initial);
        prediction=[angle(1);state(:,1)];
        error=norm(angle(3:end)-prediction(3:end))/norm(angle(3:end)-mean(angle(3:end)));
        end

        function raw=guided_capture(cfg,protocol,capture,readRun)
        previousPhase="";
        lastRefresh=tic;
        window=figure('Name','Live motor-off ringdown','NumberTitle','off');
        cleanup=onCleanup(@() delete(window(isgraphics(window))));
        axesHandle=axes(window);
        trace=plot(axesHandle,NaN,NaN);hold(axesHandle,'on');
        turningPoint=plot(axesHandle,NaN,NaN,'o');grid(axesHandle,'on');
        ylim(axesHandle,[-90 90]);
        xlabel(axesHandle,'Seconds');ylabel(axesHandle,'Filtered angle from hanging (degrees)');
        title(axesHandle,capture.Reason,'Interpreter','none');
        drawnow;
        raw=readRun( ...
            cfg.mcu,protocol,capture.Plan.MotorOff,capture.Plan.MaximumSampleCount, ...
            max(protocol.initialCommandPrimeCount,ceil(capture.Plan.SampleRateHz/2)), ...
            @(~) capture.Plan.MotorOff,@observe,@(~) capture.Plan.MotorOff, ...
            'guided motor-off ringdown',@(~,~) [],CloseOnStop=true);

            function stop=observe(run)
                stop=capture.observe(run);
                if capture.Phase~=previousPhase
                    fprintf('%s: %s\n',capture.Phase,capture.Reason);
                    previousPhase=capture.Phase;
                end
                if isgraphics(axesHandle) && isfinite(capture.BaselineRadians) && ...
                        ~isempty(run.t) && (stop || toc(lastRefresh)>=.1)
                    time=signals.RunData.elapsed_time_seconds(run.t);
                    angle=rad2deg(unwrap(double(signals.RunData.primary_output(run)))-capture.BaselineRadians);
                    set(trace,'XData',time,'YData',angle);
                    if isfinite(capture.ReleaseIndex)
                        set(turningPoint,'XData',time(capture.ReleaseIndex),'YData',angle(capture.ReleaseIndex));
                    end
                    title(axesHandle,capture.Reason,'Interpreter','none');
                    drawnow limitrate;
                    lastRefresh=tic;
                end
            end

        end
    end
end
