classdef AeropendulumEquilibriumAcquisition
    % Host-side sequencing with a short live queue; filtered measurements only.
    methods (Static)
        function [stepDataset,systemDynamics]=fit_step(cfg,protocol,map,guard,path,readRun,analyze)
        initial=AeropendulumEquilibriumMap.step_command(cfg,map);
        holds=map.Holds;
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        usable=holds.Direction=="Ascending" & holds.Stable & holds.CommandUs>initial & ...
            holds.CommandUs<=limits(2) & holds.AngleFromHangingDegrees>0 & ...
            holds.AngleFromHangingDegrees<=cfg.safeStep.maximumExcursionFromHangingDegrees;
        commands=unique([initial;sort(holds.CommandUs(usable))]);
        stepAttempts=cell(0,1);
        acquirer=SystemDynamicsAcquisition(cfg,protocol,@acquire);
        for attempt=1:numel(commands)
            plan=SystemDynamicsPlanner(commands(attempt),cfg,protocol).run();
            stepAttempts{attempt,1}=struct('StepCommandUs',commands(attempt),'Plan',plan, ...
                'RawRun',[],'BaselineRadians',NaN,'Status',struct(),'Dataset',[],'Failure',struct());
            save(path,'stepAttempts','-append');
            fprintf('Protected dynamics step %d/%d: %.0f us from motor-off.\n',attempt,numel(commands),commands(attempt));
            try
                stepDataset=acquirer.run_candidate(plan,1);
                stepAttempts{attempt}.Dataset=stepDataset;
                save(path,'stepAttempts','stepDataset','-append');
                systemDynamics=analyze(stepDataset);
                return
            catch fitError
                stepAttempts{attempt}.Failure=struct('Identifier',fitError.identifier,'Message',fitError.message);
                save(path,'stepAttempts','-append');
                if ~strcmp(fitError.identifier,'SystemDynamics:StepResponseTooSmall') || attempt==numel(commands)
                    rethrow(fitError);
                end
                fprintf('No resolvable step response at %.0f us; retrying next higher stable measured command from rest.\n',commands(attempt));
            end
        end

            function raw=acquire(runCfg,runProtocol,input,name)
                baseline=guard.wait(runCfg,runProtocol);
                [raw,status]=AeropendulumEquilibriumAcquisition.capture_sequence( ...
                    runCfg,runProtocol,input,name,baseline,readRun);
                stepAttempts{attempt}.RawRun=raw;
                stepAttempts{attempt}.BaselineRadians=baseline;
                stepAttempts{attempt}.Status=status;
                save(path,'stepAttempts','-append');
                assert(~status.Rejected,'AeropendulumDynamics:CaptureRejected','%s Evidence saved.',status.Reason);
                acquisition.RunValidator.validate_acquisition(raw,input,runProtocol,runCfg.mcu.sampleRateHz,name);
            end
        end

        function [raw,status] = capture_sequence(cfg,protocol,input,name,baseline,readRun)
        % Close immediately on a filtered-angle violation; do not drain powered commands.
        off=double(signals.ActuatorInput.lower_limit(cfg.actuators));
        lead=max(1,ceil(cfg.mcu.sampleRateHz/2));
        prime=min(numel(input),max([lead,protocol.initialCommandPrimeCount,protocol.preResponseCommandSampleCount]));
        next=prime+1;
        processed=0;
        ceiling=min(cfg.safeStep.maximumExcursionFromHangingDegrees,cfg.controller.maximumAngleDegrees);
        status=struct('Rejected',false,'Reason',"",'MaximumExcursionDegrees',ceiling);
        raw=readRun(cfg.mcu,protocol,input(1:prime),numel(input),lead, ...
            @command,@observe,@(~) off,name,@(~,~) [],CloseOnStop=true);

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
                        status.Reason="Filtered excursion ceiling reached; close acquisition for motor-off";
                    end
                    processed=n;
                end
                stop=status.Rejected;
            end
        end

        function plan = plan(cfg,dynamics)
        settings = AeropendulumEquilibriumMap.settings();
        validateattributes(settings.commandStepUs,{'numeric'},{'scalar','integer','positive'});
        validateattributes(settings.settledWindowCount,{'numeric'},{'scalar','integer','>=',2});
        validateattributes(settings.observationTimeConstants,{'numeric'},{'scalar','positive','finite'});
        validateattributes(settings.targetAnglesFromHangingDegrees,{'numeric'},{'vector','positive','finite'});
        for tolerance = settings.targetToleranceDegrees
            validateattributes(tolerance,{'numeric'},{'scalar','positive','finite'});
        end
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(isequal(size(limits),[1 2]),'EquilibriumMap:ActuatorCount','One ESC is required.');
        lower = ceil(limits(1))+settings.commandStepUs;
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
                if status.AngleLimitReached
                    lastPowered=find(double(run.u(:,1))~=off,1,'last');
                    if isempty(lastPowered), lastPowered=0; end
                    stop=n-lastPowered>=plan.SamplesPerLevel;
                    previousCount=n;
                    return
                end
                output = double(signals.RunData.primary_output(run));
                if any(~isfinite(output(previousCount+1:n)))
                    status.AngleLimitReached = true;
                    status.Reason = "Nonfinite filtered angle; motor-off";
                    current = off; return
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
                        return
                    end
                end
                previousCount=n;
                % Wait for samples of the newly requested command before advancing.
                required=plan.SamplesPerLevel;
                if branch=="Ascending" && ~movementSeen, required=discoveryCount; end
                if branch=="Baseline", required=max(required,prime+lead); end
                if double(run.u(end,1))~=current || n-lastChange+1<required, return; end
                if isfinite(baseline)
                    direction="ASC";
                    if branch=="Descending" || branch=="Return", direction="DESC"; end
                    width=min(n-lastChange+1,settings.settledWindowCount*plan.WindowSampleCount);
                    values=rad2deg(output(n-width+1:n)-baseline);
                    angle=abs(mean(values));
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
