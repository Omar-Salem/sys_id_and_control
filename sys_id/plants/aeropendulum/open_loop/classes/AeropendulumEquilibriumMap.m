classdef AeropendulumEquilibriumMap
    % One continuous ascending/descending capture; filtered-angle decisions only.
    methods (Static)
        function settings = settings()
        % Plant policy for the calibration staircase, independent of config schema.
        settings = struct('targetAnglesFromHangingDegrees',[15 30 45 60], ...
            'commandStepUs',5,'settledWindowCount',3,'observationTimeConstants',1, ...
            'maximumWindowDriftDegrees',.5,'maximumWindowMeanChangeDegrees',.5, ...
            'maximumSettledSpanDegrees',1,'targetToleranceDegrees',1);
        end

        function plan = plan(cfg,dynamics)
        settings = AeropendulumEquilibriumMap.settings();
        validateattributes(settings.commandStepUs,{'numeric'},{'scalar','integer','positive'});
        validateattributes(settings.settledWindowCount,{'numeric'},{'scalar','integer','>=',2});
        validateattributes(settings.observationTimeConstants,{'numeric'},{'scalar','positive','finite'});
        validateattributes(settings.targetAnglesFromHangingDegrees,{'numeric'},{'vector','positive','finite'});
        for tolerance = [settings.maximumWindowDriftDegrees,settings.maximumWindowMeanChangeDegrees, ...
                settings.maximumSettledSpanDegrees,settings.targetToleranceDegrees]
            validateattributes(tolerance,{'numeric'},{'scalar','positive','finite'});
        end
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(isequal(size(limits),[1 2]),'EquilibriumMap:ActuatorCount','One ESC is required.');
        lower = ceil(limits(1))+settings.commandStepUs;
        upper = floor(limits(2));
        assert(upper>lower, ...
            'EquilibriumMap:NoCommandRange','The configured ESC range must contain at least two powered levels.');
        validateattributes(dynamics.Tau,{'numeric'},{'scalar','positive','finite'});
        validateattributes(dynamics.SettlingTime,{'numeric'},{'scalar','nonnegative','finite'});
        fs = cfg.mcu.sampleRateHz;
        % Equilibrium checks need time-domain stability, not a resolved noise spectrum.
        window = max(8,ceil(settings.observationTimeConstants*dynamics.Tau*fs/settings.settledWindowCount));
        settling = ceil(dynamics.SettlingTime*fs);
        count = settling+settings.settledWindowCount*window;
        ascending = unique([lower:settings.commandStepUs:upper,upper]).';
        levels = [limits(1);ascending;flipud(ascending);limits(1)];
        directions = ["Baseline";repmat("Ascending",numel(ascending),1); ...
            repmat("Descending",numel(ascending),1);"Return"];
        commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators,repelem(levels,count));
        plan = struct('Commands',commands,'LevelsUs',levels,'Directions',directions, ...
            'SamplesPerLevel',count,'SettlingSampleCount',settling,'WindowSampleCount',window, ...
            'ExpectedSeconds',numel(commands)/fs,'CommandBoundsUs',[lower upper]);
        end

        function result = run(cfg,protocol,dynamics,path,acquireRun)
        arguments
            cfg struct
            protocol struct
            dynamics struct
            path
            acquireRun (1,1) function_handle = @AeropendulumEquilibriumAcquisition.run
        end
        plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
        save(path,'cfg','dynamics','plan');
        fprintf('Combined deadzone/equilibrium sweep: %.0f..%.0f us, ascending then descending; %.2f s per level, up to %.1f s planned signal.\n', ...
            plan.CommandBoundsUs,plan.SamplesPerLevel/cfg.mcu.sampleRateHz,plan.ExpectedSeconds);
        fprintf('Per level: %.2f s fitted settling + %d stability windows of %.2f s; unstable levels are rejected.\n', ...
            plan.SettlingSampleCount/cfg.mcu.sampleRateHz,AeropendulumEquilibriumMap.settings().settledWindowCount, ...
            plan.WindowSampleCount/cfg.mcu.sampleRateHz);
        fprintf('Motor-off baseline and return: %.0f us.\n',plan.LevelsUs(1));
        fprintf('Live filtered-angle supervision; reach %.1f ° (%.4f rad) from hanging, then staircase down.\n', ...
            cfg.safeStep.maximumExcursionFromHangingDegrees,deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees));
        fprintf('Host latency and momentum can still produce overshoot; firmware is unchanged.\n');
        [rawRun,plan,acquisitionStatus] = acquireRun(cfg,protocol,plan,dynamics);
        save(path,'rawRun','plan','acquisitionStatus','-append');
        assert(~acquisitionStatus.AngleLimitReached,'EquilibriumMap:AngleLimit', ...
            'Mapping stopped at motor-off: %s. Capture saved; do not use this map for identification.',acquisitionStatus.Reason);
        acquisition.RunValidator.validate_acquisition(rawRun,plan.Commands,protocol, ...
            cfg.mcu.sampleRateHz,'aeropendulum equilibrium map');
        result = AeropendulumEquilibriumMap.analyze(cfg,plan,rawRun);
        deadzone = result.Deadzone;
        save(path,'result','deadzone','-append');
        fprintf('Deadzone confirmed: %d; bracket %.0f..%.0f us; movement threshold %.3f ° (%.5f rad).\n', ...
            deadzone.Confirmed,deadzone.LowerBoundUs,deadzone.BreakawayCommandUs, ...
            rad2deg(deadzone.MovementThresholdRadians),deadzone.MovementThresholdRadians);
        disp(result.Holds); disp(result.Targets);
        fprintf('Hanging-reference return shift: %+.3f ° (%+.5f rad); reference stable: %d.\n', ...
            result.ReturnShiftDegrees,deg2rad(result.ReturnShiftDegrees),result.ReferenceStable);
        fprintf('Saved equilibrium map: %s\n',path);
        end

        function result = analyze(cfg,plan,rawRun)
        settings = AeropendulumEquilibriumMap.settings();
        for tolerance = [settings.maximumWindowDriftDegrees,settings.maximumWindowMeanChangeDegrees, ...
                settings.maximumSettledSpanDegrees,settings.targetToleranceDegrees]
            validateattributes(tolerance,{'numeric'},{'scalar','positive','finite'});
        end
        pitch = unwrap(double(signals.RunData.primary_output(rawRun)));
        validateattributes(pitch,{'numeric'},{'vector','finite','numel',numel(plan.Commands)});
        if any(strcmp(fieldnames(plan),'HoldEnds'))
            holdEnds = plan.HoldEnds;
            holdStarts = plan.HoldStarts;
        else
            holdEnds = (1:numel(plan.LevelsUs))'*plan.SamplesPerLevel;
            holdStarts = holdEnds-plan.SamplesPerLevel+1;
        end
        observationCount = settings.settledWindowCount*plan.WindowSampleCount;
        baselineIndices = holdEnds(1)-observationCount+(1:observationCount);
        baseline = median(pitch(baselineIndices));
        movement = cfg.validation.movementDiscovery;
        baselineSamples = pitch(baselineIndices);
        noiseSigma = 1.4826*mad(baselineSamples,1);
        movementThreshold = max(deg2rad(movement.minimumMovementDegrees), ...
            movement.minimumResponseToNoiseRatio*noiseSigma);
        movementConfirmed = false(numel(plan.LevelsUs),1);
        quiet = false(numel(plan.LevelsUs),1);
        holds = table;
        for index = 1:numel(plan.LevelsUs)
            holdCount=holdEnds(index)-holdStarts(index)+1;
            width=min(plan.WindowSampleCount,floor(holdCount/settings.settledWindowCount));
            first = holdEnds(index)-settings.settledWindowCount*width;
            indices = first+(1:settings.settledWindowCount*width);
            values = rad2deg(pitch(indices)-baseline);
            windows = reshape(values,width,settings.settledWindowCount);
            means = mean(windows,1);
            time = (0:width-1)'/cfg.mcu.sampleRateHz;
            slopes = zeros(1,settings.settledWindowCount);
            for window = 1:settings.settledWindowCount
                line = polyfit(time,windows(:,window),1);
                slopes(window) = abs(line(1))*range(time);
            end
            % Confirm sustained movement toward horizontal in every settled window.
            excursions = -deg2rad(means);
            movementConfirmed(index) = all(excursions>=movementThreshold);
            quiet(index) = all(abs(excursions)<movementThreshold);
            drift = max(slopes);
            meanChange = range(means);
            span = diff(prctile(values,[5 95]));
            stable = drift<=settings.maximumWindowDriftDegrees && ...
                meanChange<=settings.maximumWindowMeanChangeDegrees && span<=settings.maximumSettledSpanDegrees;
            quiet(index)=quiet(index) && stable;
            % Short discovery holds bracket deadzone but do not certify equilibria.
            stable=stable && holdCount>=plan.SamplesPerLevel;
            row = table(plan.Directions(index),plan.LevelsUs(index),abs(median(values)), ...
                median(pitch(indices)),drift,meanChange,span,stable, ...
                'VariableNames',{'Direction','CommandUs','AngleFromHangingDegrees', ...
                'MedianPitchRadians','MaximumWindowDriftDegrees','WindowMeanRangeDegrees', ...
                'SettledSpanDegrees','Stable'});
            holds = [holds;row]; %#ok<AGROW>
        end
        shift = rad2deg(holds.MedianPitchRadians(end)-baseline);
        referenceStable = holds.Stable(1) && holds.Stable(end) && ...
            abs(shift)<=settings.maximumWindowMeanChangeDegrees;
        ascending = find(plan.Directions=="Ascending");
        firstMoving = find(movementConfirmed(ascending) & holds.Stable(ascending),1);
        lower = plan.LevelsUs(1);
        boundary = NaN;
        if ~isempty(firstMoving)
            movingIndex = ascending(firstMoving);
            boundary = plan.LevelsUs(movingIndex);
            previous = ascending(1:firstMoving-1);
            lastQuiet = find(quiet(previous),1,'last');
            if ~isempty(lastQuiet), lower = plan.LevelsUs(previous(lastQuiet)); end
        end
        deadzone = struct('Confirmed',referenceStable && isfinite(boundary), ...
            'BaselineCommandUs',plan.LevelsUs(1),'LowerBoundUs',lower, ...
            'BreakawayCommandUs',boundary,'DeadzoneWidthUs',boundary-plan.LevelsUs(1), ...
            'MovementThresholdRadians',movementThreshold, ...
            'RequiredConsecutiveWindows',settings.settledWindowCount, ...
            'Method',"Combined equilibrium sweep; sustained filtered movement in settled windows");
        targets = table;
        for target = settings.targetAnglesFromHangingDegrees(:).'
            [up,upStatus] = AeropendulumEquilibriumMap.target(holds,"Ascending",target,settings);
            [down,downStatus] = AeropendulumEquilibriumMap.target(holds,"Descending",target,settings);
            if ~referenceStable
                up = NaN; down = NaN;
                upStatus = "Map rejected: hanging reference unstable";
                downStatus = upStatus;
            end
            targets = [targets;table(target,up,down,upStatus,downStatus,up-down, ...
                'VariableNames',{'TargetFromHangingDegrees','AscendingCommandUs','DescendingCommandUs', ...
                'AscendingStatus','DescendingStatus','HysteresisCommandDifferenceUs'})]; %#ok<AGROW>
        end
        result = struct('Holds',holds,'Targets',targets,'BaselinePitchRadians',baseline, ...
            'ReturnShiftDegrees',shift,'ReferenceStable',referenceStable,'Deadzone',deadzone);
        end
    end
    methods (Static,Access=private)
        function [command,status] = target(holds,direction,target,settings)
        command = NaN;
        status = "No stable bracket in measured range";
        branch = sortrows(holds(holds.Direction==direction,:), 'CommandUs');
        stable = branch(branch.Stable,:);
        if isempty(stable), return; end
        [distance,index] = min(abs(stable.AngleFromHangingDegrees-target));
        if distance<=settings.targetToleranceDegrees
            command = stable.CommandUs(index);
            status = "Measured within target tolerance";
            return
        end
        for index = 1:height(branch)-1
            pair = branch(index:index+1,:);
            angles = pair.AngleFromHangingDegrees;
            if all(pair.Stable) && angles(2)>angles(1) && target>=angles(1) && target<=angles(2)
                command = interp1(angles,pair.CommandUs,target);
                status = "Interpolated estimate; target hold unverified";
                return
            end
        end
        end
    end
end
