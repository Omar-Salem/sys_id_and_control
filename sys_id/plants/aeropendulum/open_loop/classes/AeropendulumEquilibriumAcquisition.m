classdef AeropendulumEquilibriumAcquisition
    % Host-side sequencing with a short live queue; filtered measurements only.
    methods (Static)
        function [raw,actual,status] = run(cfg,protocol,plan,dynamics,readRun)
        arguments
            cfg struct
            protocol struct
            plan struct
            dynamics struct
            readRun (1,1) function_handle = @acquisition.Firmware.read_interactive_hardware_run
        end
        fs = cfg.mcu.sampleRateHz;
        settings = AeropendulumEquilibriumMap.settings();
        off = plan.LevelsUs(1);
        ceiling=cfg.safeStep.maximumExcursionFromHangingDegrees;
        validateattributes(ceiling,{'numeric'},{'scalar','positive','finite'});
        lead = max(1,ceil(.5*fs));
        prime = max([lead,protocol.initialCommandPrimeCount,protocol.preResponseCommandSampleCount]);
        maximum = numel(plan.Commands)+numel(plan.LevelsUs)*(lead+1)+prime;
        current = off;
        ascending = plan.LevelsUs(plan.Directions=="Ascending");
        branch = "Baseline";
        baseline = NaN;
        discoveryWindow=max(8,ceil(AeropendulumOutputSanityAnalysis.MeasurementWindowSeconds*fs));
        discoveryCount=max(ceil(AeropendulumOutputSanityAnalysis.PlateauDurationSeconds*fs), ...
            ceil(dynamics.InputDelay*fs)+2*discoveryWindow);
        discoveryCount=min(discoveryCount,plan.SamplesPerLevel);
        movementSeen=false;
        firstMovingCommand=NaN;
        movementThreshold=deg2rad(cfg.validation.movementDiscovery.minimumMovementDegrees);
        lastChange = 1;
        previousCount = 0;
        status = struct('AngleLimitReached',false,'Reason',"Configured command ceiling reached");
        raw = readRun(cfg.mcu,protocol,off,maximum,lead,@command,@observe,@recover, ...
            'aeropendulum live deadzone/equilibrium map',@(received,total) [],CloseOnStop=true);
        acquisition.RunValidator.validate_acquisition(raw,raw.requestedInput,protocol,fs,'live equilibrium map');
        % Retain complete measured holds and the complete motor-off return.
        changes = [1;find(diff(double(raw.u(:,1)))~=0)+1];
        ends = [changes(2:end)-1;numel(raw.t)];
        keep = ends-changes+1>=discoveryCount;
        actual = plan;
        actual.LevelsUs = double(raw.u(changes(keep),1));
        actual.DiscoverySampleCount=discoveryCount;
        actual.HoldStarts = changes(keep);
        actual.HoldEnds = ends(keep);
        actual.Commands = raw.requestedInput;
        actual.Directions = strings(sum(keep),1);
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

            function value = command(~)
                value = current;
            end
            function values = recover(~)
                % CloseOnStop completes after observed motor-off, without recovery.
                values = off;
            end
            function value = next_descending_command()
                value=current-settings.commandStepUs;
                if ~isfinite(firstMovingCommand) || value<firstMovingCommand
                    value=off;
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
                        firstMovingCommand=double(run.u(end,1));
                    end
                    if branch=="Ascending" && any(excursion>=ceiling-sqrt(eps))
                        fprintf('ASC %.0f us -> %.2f ° (%.4f rad) / %.1f ° (%.4f rad)\n', ...
                            double(run.u(end,1)),max(excursion),deg2rad(max(excursion)),ceiling,deg2rad(ceiling));
                        branch="Descending";
                        current=next_descending_command();
                        status.Reason="Reached configured maximum excursion; staircase descending";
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
                    if branch=="Descending", direction="DESC"; end
                    width=min(n-lastChange+1,settings.settledWindowCount*plan.WindowSampleCount);
                    angle=rad2deg(abs(median(output(n-width+1:n))-baseline));
                    fprintf('%s %.0f us -> %.2f ° (%.4f rad) / %.1f ° (%.4f rad)\n', ...
                        direction,double(run.u(end,1)),angle,deg2rad(angle),ceiling,deg2rad(ceiling));
                end
                if branch=="Baseline"
                    baselineValues=output(n-plan.WindowSampleCount+1:n);
                    baseline=median(baselineValues);
                    movementThreshold=max(movementThreshold, ...
                        cfg.validation.movementDiscovery.minimumResponseToNoiseRatio*1.4826*mad(baselineValues,1));
                    current=ascending(1); branch="Ascending";
                elseif branch=="Ascending"
                    next=find(ascending>current,1);
                    if isempty(next)
                        branch="Descending";
                        current=next_descending_command();
                    else
                        current=ascending(next);
                    end
                elseif current==off
                    stop=true;
                    return
                else
                    current=next_descending_command();
                end
            end
        end
    end
end
