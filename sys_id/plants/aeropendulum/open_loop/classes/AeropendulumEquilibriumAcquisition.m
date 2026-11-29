classdef AeropendulumEquilibriumAcquisition
    % Host-side sequencing with a short live queue; filtered measurements only.
    methods (Static)
        function [stepDataset,systemDynamics]=fit_step(cfg,protocol,guard,path,readRun,analyze,commandFloorUs)
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        settings=AeropendulumEquilibriumMap.settings();
        increment=settings.commandStepUs;
        validateattributes(commandFloorUs,{'numeric'},{'scalar','finite','>=',limits(1),'<',limits(2)});
        margin=cfg.safeStep.thrustDeadzoneStartMarginUs;
        validateattributes(margin,{'numeric'},{'scalar','finite','integer','positive'});
        firstCommand=commandFloorUs+margin;
        assert(firstCommand<=limits(2),'Aeropendulum:DiscoveryCommandRange', ...
            'Thrust-map deadzone plus discovery margin exceeds the configured command upper limit.');
        commands=unique([(firstCommand:increment:limits(2))';limits(2)]);
        stepAttempts=cell(0,1);
        reuseBaseline=false;
        acquirer=SystemDynamicsAcquisition(cfg,protocol,@acquire);
        for attempt=1:numel(commands)
            plan=SystemDynamicsPlanner.step_plan(cfg,limits(1),commands(attempt));
            stepAttempts{attempt,1}=struct('StepCommandUs',commands(attempt),'Plan',plan, ...
                'RawRun',[],'BaselineRadians',NaN,'Status',struct(),'NoMovement',false,'Dataset',[],'Failure',struct());
            save(path,'stepAttempts','-append');
            fprintf('Protected dynamics step %d/%d: %.0f us from motor-off.\n',attempt,numel(commands),commands(attempt));
            try
                stepDataset=acquirer.run_candidate(plan,1);
                stepAttempts{attempt}.Dataset=stepDataset;
                save(path,'stepAttempts','stepDataset','-append');
                systemDynamics=analyze(stepDataset);
                stepDataset.DiscoveryAttempts=stepAttempts;
                return
            catch fitError
                stepAttempts{attempt}.Failure=struct('Identifier',fitError.identifier,'Message',fitError.message);
                save(path,'stepAttempts','-append');
                retryable=ismember(string(fitError.identifier), ...
                    ["SystemDynamics:StepResponseTooSmall","AeropendulumDynamics:PoorFit", ...
                    "SystemDynamics:UnresolvedStepShape","SystemDynamics:StepShapeMismatch", ...
                    "AeropendulumDynamics:UnderSampledFit","AeropendulumDynamics:UnresolvedFitWindow"]);
                if ~retryable || attempt==numel(commands)
                    rethrow(fitError);
                end
                fprintf('Step %.0f us rejected (%s); retrying next incremental command from hanging rest.\n', ...
                    commands(attempt),fitError.message);
            end
        end

            function raw=acquire(runCfg,runProtocol,input,name)
                if reuseBaseline
                    baseline=guard.BaselineOutput;
                else
                    baseline=guard.wait(runCfg,runProtocol);
                end
                reuseBaseline=false;
                noMovement=false;
                [raw,status]=AeropendulumEquilibriumAcquisition.capture_sequence( ...
                    runCfg,runProtocol,input,name,baseline,@read_step);
                stepAttempts{attempt}.RawRun=raw;
                stepAttempts{attempt}.BaselineRadians=baseline;
                stepAttempts{attempt}.Status=status;
                save(path,'stepAttempts','-append');
                assert(~status.Rejected,'AeropendulumDynamics:CaptureRejected','%s Evidence saved.',status.Reason);
                expected=input;
                if noMovement, expected=input(1:numel(raw.t),:); end
                acquisition.RunValidator.validate_acquisition(raw,expected,runProtocol,runCfg.mcu.sampleRateHz,name);
                output=double(signals.RunData.primary_output(raw));
                count=round(AeropendulumBaselineGuard.ObservationSeconds*runCfg.mcu.sampleRateHz);
                tolerance=deg2rad(runCfg.validation.movementDiscovery.maximumRestSpanDegrees);
                reuseBaseline=true;
                for first=1:count:numel(output)
                    window=output(first:min(first+count-1,numel(output)));
                    [~,~,stable,atBaseline]=AeropendulumBaselineGuard.rest_status(window,baseline,tolerance);
                    reuseBaseline=reuseBaseline && stable && atBaseline;
                end
                if noMovement
                    stepAttempts{attempt}.NoMovement=true;
                    error('SystemDynamics:StepResponseTooSmall','No movement during the short discovery hold.');
                end

                function captured=read_step(mcu,contract,initial,total,lead,command,observe,recover,runName,progress,optionName,closeOnStop)
                    settings=AeropendulumEquilibriumMap.settings();
                    window=ceil(settings.discoveryWindowSeconds*mcu.sampleRateHz);
                    required=max(ceil(settings.discoveryHoldSeconds*mcu.sampleRateHz),2*window);
                    observedSampleCount=0;
                    baselineCentre=NaN;
                    movementThreshold=NaN;
                    captured=readRun(mcu,contract,initial,total,lead,command,@observe_step,recover, ...
                        runName,progress,optionName,closeOnStop);
                    function stop=observe_step(run)
                        stop=observe(run);
                        sampleCount=numel(run.t);
                        if stop || sampleCount==observedSampleCount, return; end
                        observedSampleCount=sampleCount;
                        powered=find(double(run.u(:,1))~=double(signals.ActuatorInput.lower_limit(runCfg.actuators)),1);
                        if isempty(powered) || numel(run.t)-powered+1<required, return; end
                        output=double(signals.RunData.primary_output(run));
                        if isnan(movementThreshold)
                            preStep=output(1:powered-1);
                            limits=AeropendulumEquilibriumMap.baseline_limits(runCfg,preStep);
                            baselineCentre=median(preStep);
                            movementThreshold=limits.MovementThresholdRadians;
                        end
                        noMovement=all(abs(output(powered:end)-baselineCentre)<=movementThreshold);
                        stop=noMovement;
                    end
                end
            end
        end

        function [raw,status] = capture_sequence(cfg,protocol,input,name,baseline,readRun)
        % Close immediately on a filtered-angle violation; do not drain powered commands.
        off=double(signals.ActuatorInput.lower_limit(cfg.actuators));
        lead=max(1,ceil(cfg.mcu.sampleRateHz/2));
        prime=min(numel(input),max([lead,protocol.initialCommandPrimeCount,protocol.preResponseCommandSampleCount]));
        next=prime+1;
        processed=0;
        ceiling=cfg.controller.maximumAngleDegrees;
        status=struct('Rejected',false,'Reason',"",'MaximumExcursionDegrees',ceiling);
        raw=readRun(cfg.mcu,protocol,input(1:prime),numel(input),lead, ...
            @command,@observe,@(~) off,name,@(~,~) [],CloseOnStop=true);
        raw.HangingBaselineRadians=baseline;

            function value=command(~)
                value=input(next);
                next=next+1;
            end
            function stop=observe(run)
                n=numel(run.t);
                if n>processed
                    output=double(signals.RunData.primary_output(run));
                    fresh=output(processed+1:n);
                    if any(~isfinite(fresh))
                        status.Rejected=true;
                        status.Reason="Nonfinite filtered angle; close acquisition for motor-off";
                    elseif any(abs(fresh-baseline)>=deg2rad(ceiling))
                        status.Rejected=true;
                        status.Reason="Filtered controller angle limit reached; close acquisition for motor-off";
                    end
                    processed=n;
                end
                stop=status.Rejected;
            end
        end

        function plan = plan(cfg,dynamics,firstPoweredCommand)
        settings = AeropendulumEquilibriumMap.settings();
        validateattributes(settings.commandStepUs,{'numeric'},{'scalar','integer','positive'});
        validateattributes(settings.settledWindowCount,{'numeric'},{'scalar','integer','>=',2});
        validateattributes(settings.observationTimeConstants,{'numeric'},{'scalar','positive','finite'});
        for tolerance = settings.targetToleranceDegrees
            validateattributes(tolerance,{'numeric'},{'scalar','positive','finite'});
        end
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(isequal(size(limits),[1 2]),'EquilibriumMap:ActuatorCount','One ESC is required.');
        validateattributes(firstPoweredCommand,{'numeric'},{'scalar','finite','real','integer','>',limits(1)});
        lower = firstPoweredCommand;
        upper = floor(limits(2));
        assert(upper>lower, ...
            'EquilibriumMap:NoCommandRange','The configured ESC range must contain at least two powered levels.');
        fs = cfg.mcu.sampleRateHz;
        if isempty(dynamics)
            % Discovery precedes the dynamics fit: observe every level conservatively.
            settling=ceil(settings.initialSettlingSeconds*fs);
            window=max(8,ceil(settings.initialWindowSeconds*fs));
        else
            validateattributes(dynamics.Tau,{'numeric'},{'scalar','positive','finite'});
            validateattributes(dynamics.SettlingTime,{'numeric'},{'scalar','nonnegative','finite'});
            window=max(8,ceil(settings.observationTimeConstants*dynamics.Tau*fs/settings.settledWindowCount));
            settling=ceil(dynamics.SettlingTime*fs);
        end
        count = settling+settings.settledWindowCount*window;
        ascending = unique([lower:settings.commandStepUs:upper,upper]).';
        levels = [limits(1);ascending;flipud(ascending);limits(1)];
        directions = ["Baseline";repmat("Ascending",numel(ascending),1); ...
            repmat("Descending",numel(ascending),1);"Return"];
        commands = signals.StaircaseInput.build(cfg.actuators,levels,count);
        plan = struct('Commands',commands,'LevelsUs',levels,'Directions',directions, ...
            'SamplesPerLevel',count,'SettlingSampleCount',settling,'WindowSampleCount',window, ...
            'ExpectedSeconds',numel(commands)/fs,'CommandBoundsUs',[lower upper]);
        end


        function [raw,actual,status] = run(cfg,protocol,plan,dynamics,readRun)
        arguments
            cfg struct
            protocol struct
            plan struct
            dynamics
            readRun (1,1) function_handle = @acquisition.Firmware.read_interactive_hardware_run
        end
        fs = cfg.mcu.sampleRateHz;
        settings = AeropendulumEquilibriumMap.settings();
        off = plan.LevelsUs(1);
        ceiling=cfg.safeStep.maximumExcursionFromHangingDegrees;
        validateattributes(ceiling,{'numeric'},{'scalar','positive','finite'});
        lead = max(1,ceil(.5*fs));
        prime = max([lead,protocol.initialCommandPrimeCount,protocol.preResponseCommandSampleCount]);
        holdBudget=max(plan.SamplesPerLevel,ceil(cfg.validation.movementDiscovery.maximumRestWaitSeconds*fs));
        maximum = numel(plan.LevelsUs)*(holdBudget+lead+1)+prime;
        current = off;
        ascending = plan.LevelsUs(plan.Directions=="Ascending");
        branch = "Baseline";
        baseline = NaN;
        discoveryCount=AeropendulumEquilibriumAcquisition.discovery_count(cfg,plan,dynamics);
        movementSeen=false;
        movementThreshold=Inf;
        lastChange = 1;
        previousCount = 0;
        responseBound=-Inf;
        outputDirection=0;
        status = struct('AngleLimitReached',false,'Reason',"Configured command ceiling reached");
        raw = readRun(cfg.mcu,protocol,off,maximum,lead,@command,@observe,@recover, ...
            'aeropendulum live deadzone/equilibrium map',@(received,total) [],CloseOnStop=true);
        acquisition.RunValidator.validate_acquisition(raw,raw.requestedInput,protocol,fs,'live equilibrium map');
        actual=AeropendulumEquilibriumAcquisition.record_holds(raw,plan,discoveryCount,off);

            function value = command(~)
                value = current;
            end
            function values = recover(~)
                % CloseOnStop completes after observed motor-off, without recovery.
                values = off;
            end
            function descend()
                current=current-settings.commandStepUs;
                branch="Descending";
                if current<ascending(1)
                    current=off;
                    branch="Return";
                end
            end
            function stop = observe(run)
                stop = false;
                n = numel(run.t);
                if n<=previousCount, return; end
                output = double(signals.RunData.primary_output(run));
                if any(~isfinite(output(previousCount+1:n)))
                    status.AngleLimitReached = true;
                    status.Reason = "Nonfinite filtered angle; motor-off";
                    current = off; stop=true; return
                end
                transitions = find(diff(double(run.u(:,1)))~=0,1,'last');
                if ~isempty(transitions), lastChange=transitions+1; end
                if isfinite(baseline)
                    excursion = rad2deg(abs(output(previousCount+1:n)-baseline));
                    if ~movementSeen && any(excursion>=rad2deg(movementThreshold))
                        movementSeen=true;
                    end
                    if any(excursion>=cfg.controller.maximumAngleDegrees)
                        current=off;
                        status.AngleLimitReached=true;
                        status.Reason="Physical angle limit reached; motor-off";
                        previousCount=n;
                        stop=true;
                        return
                    end
                end
                previousCount=n;
                % Wait for samples of the newly requested command before advancing.
                required=plan.SamplesPerLevel;
                if branch=="Ascending" && ~movementSeen, required=discoveryCount; end
                if branch=="Baseline", required=max(required,prime+lead); end
                if double(run.u(end,1))~=current || n-lastChange+1<required, return; end
                if branch=="Return"
                    width=settings.settledWindowCount*plan.WindowSampleCount;
                    values=output(n-width+1:n)-baseline;
                    statistics=PlateauAnalysis.summarize(reshape(values,plan.WindowSampleCount,settings.settledWindowCount));
                    tolerance=deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees);
                    fullWindow=PlateauAnalysis.summarize(values);
                    atRest=all(abs(statistics.Median)<=tolerance) && ...
                        fullWindow.Span<=tolerance && range(statistics.Mean)<=tolerance && ...
                        all(statistics.DriftSpan<=tolerance);
                    if ~atRest
                        if n-lastChange+1<holdBudget, return; end
                        status.AngleLimitReached=true;
                        status.Reason="Motor-off return did not reach stable hanging rest within the rest-wait budget";
                        stop=true;
                        return
                    end
                end
                if isfinite(baseline)
                    direction="ASC";
                    if branch=="Descending" || branch=="Return", direction="DESC"; end
                    width=min(n-lastChange+1,settings.settledWindowCount*plan.WindowSampleCount);
                    values=rad2deg(output(n-width+1:n)-baseline);
                    angle=abs(mean(values));
                    tolerance=rad2deg(movementThreshold);
                    if required==plan.SamplesPerLevel && branch~="Return"
                        statistics=PlateauAnalysis.summarize(reshape(values,plan.WindowSampleCount,settings.settledWindowCount));
                        tolerance=max(rad2deg(movementThreshold), ...
                            cfg.validation.movementDiscovery.minimumResponseToNoiseRatio*median(statistics.DetrendedSigma));
                        stable=max(statistics.DriftSpan)<=tolerance && range(statistics.Mean)<=tolerance && ...
                            diff(prctile(values,[5 95]))<=tolerance;
                        if ~stable
                            if n-lastChange+1<holdBudget, return; end
                            fprintf('%s %.0f us: unsettled; motor-off.\n',direction,current);
                            current=off; status.AngleLimitReached=true;
                            status.Reason="Hold did not settle within the rest-wait budget";
                            stop=true;
                            return
                        end
                    end
                    if required==plan.SamplesPerLevel && ismember(branch,["Ascending","Descending"])
                        if outputDirection==0
                            outputDirection=AeropendulumOutputSanityPolicy.discover_direction( ...
                                statistics.Mean,rad2deg(movementThreshold));
                        end
                        signedAngle=outputDirection*mean(values);
                        if signedAngle < -tolerance
                            current=off; stop=true;
                            status.AngleLimitReached=true;
                            status.Reason="Settled response crossed hanging against the discovered output direction; motor-off";
                            return
                        end
                        if branch=="Ascending"
                            reversed=responseBound>signedAngle+tolerance;
                            responseBound=max(responseBound,signedAngle-tolerance);
                        else
                            reversed=responseBound<signedAngle-tolerance;
                            responseBound=min(responseBound,signedAngle+tolerance);
                        end
                        if reversed
                            current=off; stop=true;
                            status.AngleLimitReached=true;
                            status.Reason="Settled equilibrium response reversed beyond measured noise limits; motor-off";
                            return
                        end
                    end
                    AeropendulumEquilibriumAcquisition.report(direction,double(run.u(end,1)),angle,ceiling);
                end
                switch branch
                    case "Baseline"
                        width=settings.settledWindowCount*plan.WindowSampleCount;
                        baselineValues=output(n-width+1:n);
                        limits=AeropendulumEquilibriumMap.baseline_limits(cfg,baselineValues);
                        baseline=median(baselineValues);
                        movementThreshold=limits.MovementThresholdRadians;
                        current=ascending(1);
                        branch="Ascending";
                    case "Ascending"
                        next=find(ascending>current,1);
                        if angle>=ceiling || isempty(next)
                            responseBound=angle+tolerance;
                            descend();
                            status.Reason="Reached configured target after complete hold; staircase descending";
                        else
                            current=ascending(next);
                        end
                    case "Descending"
                        % A complete quiet hold near hanging ends the powered sweep.
                        width=plan.WindowSampleCount;
                        values=output(n-settings.settledWindowCount*width+1:n)-baseline;
                        windows=reshape(values,width,settings.settledWindowCount);
                        stats=PlateauAnalysis.summarize(windows);
                        tolerance=deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees);
                        if all(abs(stats.Median)<=tolerance) && ...
                                all(stats.Span<=tolerance) && all(stats.DriftSpan<=tolerance)
                            current=off;
                            branch="Return";
                            status.Reason="Descending sweep reached hanging rest; motor-off";
                        else
                            descend();
                        end
                    case "Return"
                        stop=true;
                end
            end
        end
    end
    methods (Static,Access=private)
        function count = discovery_count(cfg,plan,dynamics)
        count=plan.SamplesPerLevel;
        fs=cfg.mcu.sampleRateHz;
        window=max(8,ceil(AeropendulumEquilibriumMap.settings().discoveryWindowSeconds*fs));
        count=min(count,max(ceil(AeropendulumEquilibriumMap.settings().discoveryHoldSeconds*fs),2*window));
        if ~isempty(dynamics)
            count=min(plan.SamplesPerLevel,max(count,ceil(dynamics.InputDelay*fs)+2*window));
        end
        end

        function actual = record_holds(raw,plan,discoveryCount,off)
        % Retain complete measured holds and the complete motor-off return.
        [levels,starts,ends]=signals.StaircaseInput.observed(raw.u(:,1),discoveryCount);
        actual = plan;
        actual.LevelsUs=levels;
        actual.DiscoverySampleCount=discoveryCount;
        actual.HoldStarts=starts;
        actual.HoldEnds=ends;
        actual.Commands = raw.requestedInput;
        actual.Directions = strings(numel(levels),1);
        descending = false;
        for k = 1:numel(actual.LevelsUs)
            if k==1
                actual.Directions(k) = "Baseline";
            elseif actual.LevelsUs(k)==off
                actual.Directions(k) = "Return";
            else
                descending = descending || actual.LevelsUs(k)<actual.LevelsUs(k-1);
                if descending, actual.Directions(k)="Descending";
                else, actual.Directions(k)="Ascending"; end
            end
        end

        end

        function report(direction,command,angle,ceiling)
        fprintf('%s %.0f us -> %.2f° (%.4f rad) / %.1f° (%.4f rad)\n', ...
            direction,command,angle,deg2rad(angle),ceiling,deg2rad(ceiling));
        end
    end
end
