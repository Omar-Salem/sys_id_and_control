classdef AeropendulumRingdown
    methods (Static)
        function result = run(cfg,protocol,dynamics,guard,path,map,readRun)
        arguments
            cfg struct
            protocol struct
            dynamics struct
            guard
            path
            map struct
            readRun (1,1) function_handle = @acquisition.Firmware.read_interactive_hardware_run
        end
        fs=cfg.mcu.sampleRateHz;
        validateattributes(fs,{'numeric'},{'scalar','positive','finite'});
        validateattributes(dynamics.NaturalFrequencyRadPerSecond,{'numeric'},{'scalar','positive','finite'});
        validateattributes(dynamics.SettlingTime,{'numeric'},{'scalar','nonnegative','finite'});
        off=signals.ActuatorInput.lower_limit(cfg.actuators);
        duration=max(dynamics.SettlingTime,6*2*pi/dynamics.NaturalFrequencyRadPerSecond);
        releaseAngles=cfg.safeStep.maximumExcursionFromHangingDegrees*[.25 .5 .75];
        reachable=map.Holds(map.Holds.Stable & map.Holds.Direction=="Ascending" & ...
            map.Holds.CommandUs>=map.Deadzone.BreakawayCommandUs & ...
            map.Holds.AngleFromHangingDegrees<cfg.safeStep.maximumExcursionFromHangingDegrees,:);
        assert(~isempty(reachable),'Ringdown:MissingCoverage','No stable powered release angle is available.');
        releaseAngles=max(min(reachable.AngleFromHangingDegrees),releaseAngles);
        liftCommands=arrayfun(@(angle) AeropendulumEquilibriumMap.command_for_angle(cfg,map,angle),releaseAngles);
        assert(numel(unique(liftCommands))==3,'Ringdown:MissingCoverage','Three distinct mapped release commands are required.');
        rawRuns=cell(0,1); poweredRuns=cell(0,1);
        baseline=guard.BaselineOutput; noiseSigma=guard.BaselineNoiseSigma;
        save(path,'cfg','dynamics','releaseAngles','liftCommands','baseline','noiseSigma','rawRuns','poweredRuns');
        for index=1:numel(releaseAngles)
            baseline=guard.wait(cfg,protocol);
            [raw,status]=AeropendulumRingdown.capture_release( ...
                cfg,protocol,dynamics,baseline,noiseSigma,liftCommands(index),releaseAngles(index),duration,readRun);
            poweredRuns{index,1}=raw;
            save(path,'poweredRuns','status','-append');
            assert(strlength(status)==0,'Ringdown:ReleaseRejected','%s. Capture saved.',status);
            acquisition.RunValidator.validate_acquisition(raw,raw.requestedInput,protocol,fs,'automatic ring-down');
            lastPowered=find(double(raw.u(:,1))~=off,1,'last');
            % Exclude transport delay and the first oscillation after shutdown.
            first=lastPowered+1+ceil((dynamics.InputDelay+2*pi/dynamics.NaturalFrequencyRadPerSecond)*fs);
            assert(first<numel(raw.t),'Ringdown:ShortReturn','Insufficient motor-off evidence after shutdown.');
            rawRuns{index,1}=struct('t',raw.t(first:end),'u',raw.u(first:end,:),'y',raw.y(first:end,:));
            save(path,'baseline','rawRuns','-append');
        end
        result=AeropendulumRingdown.analyze(cfg,rawRuns,baseline,noiseSigma);
        save(path,'result','-append');
        fprintf('Ring-down: %s\n',result.Reason);
        if ~isempty(result.Candidates)
            summary=removevars(result.Candidates,'Model');
            disp(summary);
            writetable(summary,replace(string(path),'.mat','_friction.csv'));
        end
        if result.Usable
            fprintf('Natural frequency %.4f rad/s (%.4f Hz); normalized viscous damping %.4f 1/s; damping ratio %.4f.\n', ...
                result.NaturalFrequencyRadPerSecond,result.NaturalFrequencyRadPerSecond/(2*pi),result.Damping,result.DampingRatio);
        end
        end

        function result = analyze(cfg,rawRuns,baseline,noiseSigma)
        arguments
            cfg struct
            rawRuns cell
            baseline (1,1) double {mustBeFinite}
            noiseSigma (1,1) double {mustBeFinite,mustBeNonnegative} = 0
        end
        result=struct('Usable',false,'Reason',"Insufficient oscillatory releases", ...
            'Training',[],'Validation',[],'Candidates',table,'GravityGain',NaN, ...
            'Damping',NaN,'Coulomb',0,'QuadraticDrag',0,'FrictionSpeedScale',1,'NaturalFrequencyRadPerSecond',NaN,'DampingRatio',NaN, ...
            'MomentOfInertiaKgM2',NaN,'BaselineNoiseSigma',noiseSigma,'RawRuns',{rawRuns});
        data=cell(numel(rawRuns),1); frequencies=nan(numel(rawRuns),1);
        fs=cfg.mcu.sampleRateHz;
        off=signals.ActuatorInput.lower_limit(cfg.actuators);
        for index=1:numel(rawRuns)
            raw=rawRuns{index};
            assert(all(double(raw.u(:))==off),'Ringdown:PoweredCapture','Only motor-off captures can identify free mechanics.');
            y=unwrap(double(signals.RunData.primary_output(raw)))-baseline;
            acquisition.RunValidator.validate_finite_vector(y,'y','ring-down');
            threshold=max(sqrt(eps)*max([1;abs(y)]), ...
                cfg.validation.movementDiscovery.minimumResponseToNoiseRatio*noiseSigma);
            [positive,up]=findpeaks(y,'MinPeakProminence',threshold);
            [negative,down]=findpeaks(-y,'MinPeakProminence',threshold);
            up=up(positive>threshold); down=down(negative>threshold);
            if numel(up)<3 || numel(down)<2
                result.Reason="Release "+index+" lacks three resolved positive peaks and two negative peaks; no mechanical seed accepted.";
                return
            end
            frequencies(index)=2*pi*fs/median(diff(up));
            % Begin at a measured turning point: zero rate, no hand-held plateau.
            first=min(up(1),down(1));
            data{index}=iddata(y(first:end),zeros(numel(y)-first+1,1),1/fs);
            data{index}.ExperimentName={sprintf('ringdown_%d',index)};
        end
        if numel(data)<3, return; end
        result.Training=merge(data{1:end-1});
        result.Validation=data{end};
        frequency=median(frequencies(1:end-1));
        families=["Viscous";"Viscous + smooth Coulomb";"Viscous + quadratic drag"];
        fits=cell(3,1); validationError=inf(3,1); failures=strings(3,1);
        options=nlgreyestOptions('Display','off');
        options.SearchOptions.MaxIterations=cfg.identification.modelSelection.maximumFitIterations;
        speedScale=max(sqrt(eps),frequency*deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees));
        for index=1:3
            try
                initial=zeros(3,numel(data)-1);
                for experiment=1:numel(data)-1
                    initial(1,experiment)=data{experiment}.OutputData(1);
                end
                model=idnlgrey('aeropendulum_equilibrium_eom',[1 1 3], ...
                    [frequency^2;.1*frequency;0;0;0;.1;0;0],initial,0);
                model.FileArgument={struct('MotorOffCommandUs',0,'CommandSpanUs',1, ...
                    'NormalizedDeadband',0,'Direction',1,'FrictionSpeedScale',speedScale)};
                for parameter=1:8
                    model.Parameters(parameter).Minimum=0;
                    model.Parameters(parameter).Fixed=parameter>=3;
                end
                model.Parameters(1).Minimum=eps;
                if index>1, model.Parameters(index+5).Fixed=false; end
                model.Parameters(6).Minimum=eps;
                model.InitialStates(1).Fixed=false;
                model.InitialStates(2).Fixed=false;
                fitted=nlgreyest(result.Training,model,options);
                values=[fitted.Parameters.Value];
                held=result.Validation.OutputData;
                time=(0:numel(held)-1)'/fs;
                [~,states]=ode45(@(t,x) ringdown_rate(t,x,values,speedScale),time,[held(1);0;0]);
                validationError(index)=sqrt(mean((held-states(:,1)).^2));
                fits{index}=fitted;
            catch exception
                failures(index)=string(exception.message);
            end
        end
        parameters=nan(3,4);
        for index=1:3
            if ~isempty(fits{index}), values=[fits{index}.Parameters.Value]; parameters(index,:)=values([1 2 7 8]); end
        end
        result.Candidates=table(families,validationError,failures,fits, ...
            'VariableNames',{'FrictionModel','ValidationRmsRadians','Failure','Model'});
        result.Candidates.GravityGain=parameters(:,1);
        result.Candidates.ViscousPerInertia=parameters(:,2);
        result.Candidates.CoulombPerInertia=parameters(:,3);
        result.Candidates.QuadraticDragPerInertia=parameters(:,4);
        [bestError,best]=min(validationError);
        validationSpan=range(result.Validation.OutputData);
        limit=cfg.validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio*validationSpan;
        if ~isfinite(bestError) || bestError>limit
            result.Reason="Mechanical fit failed the independent release RMS requirement."; return
        end
        values=[fits{best}.Parameters.Value];
        result.GravityGain=values(1); result.Damping=values(2);
        result.Coulomb=values(7); result.QuadraticDrag=values(8);
        result.FrictionSpeedScale=speedScale;
        result.NaturalFrequencyRadPerSecond=sqrt(values(1));
        result.DampingRatio=values(2)/(2*sqrt(values(1)));
        result.Usable=true;
        result.Reason=families(best)+" passed an independent release; seeds the powered ODE. Physical inertia requires measured mass and COM distance.";
        end
    end
    methods (Static)
        function [raw,failure] = capture_release(cfg,protocol,dynamics,baseline,noiseSigma,lift,target,duration,readRun)
        fs=cfg.mcu.sampleRateHz;
        off=signals.ActuatorInput.lower_limit(cfg.actuators);
        plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics);
        width=plan.WindowSampleCount; windows=AeropendulumEquilibriumMap.settings().settledWindowCount;
        lead=max(1,ceil(.5*fs));
        liftBudget=max(plan.SamplesPerLevel,ceil(AeropendulumEquilibriumMap.settings().initialSettlingSeconds*fs)+width*windows);
        maximum=liftBudget+ceil(duration*fs)+2*lead+protocol.initialCommandPrimeCount+protocol.preResponseCommandSampleCount;
        current=lift; released=false; failure="";
        fprintf('Automatic ring-down: %.0f us to %.1f° (%.4f rad), then motor-off.\n',lift,target,deg2rad(target));
        raw=readRun(cfg.mcu,protocol,off,maximum,lead,@command,@observe, ...
            @(~) repmat(off,maximum,1),'automatic ring-down',@(received,total) [],CloseOnStop=true);
        if ~released && strlength(failure)==0, failure="No verified release was completed"; end

            function value = command(~)
                value=current;
            end

            function stop = observe(run)
                stop=false;
                y=double(signals.RunData.primary_output(run));
                if isempty(y), return; end
                if any(~isfinite(y)) || any(abs(y-baseline)>=deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees))
                    failure="Invalid filtered output or excursion limit reached";
                    current=off; released=true;
                end
                if released
                    last=find(double(run.u(:,1))~=off,1,'last');
                    if isempty(last), last=0; end
                    stop=numel(y)-last>=ceil(duration*fs);
                    return
                end
                first=find(double(run.u(:,1))==lift,1);
                if isempty(first) || numel(y)-first+1<plan.SamplesPerLevel, return; end
                values=rad2deg(y(end-width*windows+1:end)-baseline);
                stats=PlateauAnalysis.summarize(reshape(values,width,windows));
                tolerance=max(rad2deg(noiseSigma)*cfg.validation.movementDiscovery.minimumResponseToNoiseRatio, ...
                    median(stats.DetrendedSigma)*cfg.validation.movementDiscovery.minimumResponseToNoiseRatio);
                tolerance=max(tolerance,rad2deg(sqrt(eps)));
                settled=max(stats.DriftSpan)<=tolerance && range(stats.Mean)<=tolerance;
                if ~settled && numel(y)-first+1<liftBudget, return; end
                if ~settled
                    failure=string(sprintf('Mapped lift did not settle: drift %.3f°, window change %.3f°, limit %.3f°', ...
                        max(stats.DriftSpan),range(stats.Mean),tolerance));
                else
                    fprintf('Ring-down release at %.2f° (%.4f rad).\n',abs(median(values)),deg2rad(abs(median(values))));
                end
                current=off; released=true;
            end
        end
    end
end

function dx = ringdown_rate(t,x,parameters,speedScale)
data=struct('MotorOffCommandUs',0,'CommandSpanUs',1,'NormalizedDeadband',0, ...
    'Direction',1,'FrictionSpeedScale',speedScale);
[dx,~]=aeropendulum_equilibrium_eom(t,x,0,parameters(1),parameters(2), ...
    parameters(3),parameters(4),parameters(5),parameters(6),parameters(7),parameters(8),{data});
end
