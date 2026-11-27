classdef AeropendulumEquilibriumMap
    % Analyze filtered equilibrium holds and look up measured command coverage.
    methods (Static)
        function settings = settings()
        % Plant policy for the calibration staircase, independent of config schema.
        settings = struct('discoveryWindowSeconds',.2,'discoveryHoldSeconds',.4, ...
            'initialSettlingSeconds',5,'initialWindowSeconds',1, ...
            'commandStepUs',5, ...
            'settledWindowCount',3,'observationTimeConstants',1, ...
            'targetToleranceDegrees',1);
        end

        function limits = baseline_limits(cfg,samples)
        % Call only on motor-off baseline samples; freeze for the full capture.
        validateattributes(samples,{'numeric'},{'vector','nonempty','finite'});
        movement=cfg.validation.movementDiscovery;
        span=diff(prctile(samples,[5 95]));
        assert(span<=deg2rad(movement.maximumRestSpanDegrees), ...
            'AeropendulumBaseline:NotAtRest','Filtered motor-off baseline is not stationary enough to calibrate detection.');
        sigma=signals.robust_standard_deviation(samples(:), 1);
        % No sensor-resolution metadata exists: retain a numerical floor only.
        resolution=sqrt(eps)*max([1;abs(samples(:))]);
        threshold=max(resolution,movement.minimumResponseToNoiseRatio*sigma);
        limits=struct('NoiseSigmaRadians',sigma,'MovementThresholdRadians',threshold);
        end

        function command = step_command(cfg,map)
        target=min(map.Targets.TargetFromHangingDegrees);
        assert(target<cfg.safeStep.maximumExcursionFromHangingDegrees, ...
            'EquilibriumMap:StepTargetMargin','The dynamics target must be below the live excursion ceiling.');
        command=AeropendulumEquilibriumMap.command_for_angle(cfg,map,target);
        end

        function command = command_for_angle(cfg,map,target)
        assert(map.ReferenceStable && map.Deadzone.Confirmed, ...
            'EquilibriumMap:UnusableStepMap','Step selection requires a stable hanging reference and confirmed deadzone.');
        validateattributes(target,{'numeric'},{'scalar','positive','finite'});
        settings=AeropendulumEquilibriumMap.settings();
        settings.targetToleranceDegrees=0;
        [command,~]=AeropendulumEquilibriumMap.target(map.Holds,"Ascending",target,settings);
        assert(isfinite(command),'EquilibriumMap:MissingStepCoverage', ...
            'No stable ascending bracket for the step target %.2f° (%.4f rad). Do not extrapolate.',target,deg2rad(target));
        command=round(command);
        bounds=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(command>bounds(1) && command<=bounds(2),'EquilibriumMap:StepCommandBounds', ...
            'Mapped step command is outside the powered ESC range.');
        command=double(signals.ActuatorInput.cast_actuator_input_values(cfg.actuators,command));
        fprintf('Mapped step: %.0f us for %.2f° (%.4f rad) from hanging.\n',command,target,deg2rad(target));
        end

        function result = analyze(cfg,plan,rawRun)
        settings = AeropendulumEquilibriumMap.settings();
        for tolerance = settings.targetToleranceDegrees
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
        baselineSamples = pitch(baselineIndices);
        limits=AeropendulumEquilibriumMap.baseline_limits(cfg,baselineSamples);
        movementThreshold=limits.MovementThresholdRadians;
        baselineStabilityDegrees=rad2deg(movementThreshold);
        referenceToleranceDegrees=cfg.validation.movementDiscovery.maximumRestSpanDegrees;
        movementConfirmed = false(numel(plan.LevelsUs),1);
        quiet = false(numel(plan.LevelsUs),1);
        holds = table;
        outputDirection=0;
        for index = 1:numel(plan.LevelsUs)
            holdCount=holdEnds(index)-holdStarts(index)+1;
            width=min(plan.WindowSampleCount,floor(holdCount/settings.settledWindowCount));
            first = holdEnds(index)-settings.settledWindowCount*width;
            indices = first+(1:settings.settledWindowCount*width);
            values = rad2deg(pitch(indices)-baseline);
            windows = reshape(values,width,settings.settledWindowCount);
            statistics=PlateauAnalysis.summarize(windows);
            stabilityDegrees=referenceToleranceDegrees;
            if plan.LevelsUs(index)~=plan.LevelsUs(1)
                % Remove linear drift before estimating powered vibration. The
                % drift itself must still pass; it cannot inflate its own limit.
                poweredNoise=median(statistics.DetrendedSigma);
                stabilityDegrees=max(baselineStabilityDegrees, ...
                    cfg.validation.movementDiscovery.minimumResponseToNoiseRatio*poweredNoise);
            end
            means=statistics.Mean;
            excursions=deg2rad(means);
            quiet(index)=all(abs(excursions)<movementThreshold);
            drift = max(statistics.DriftSpan);
            meanChange = range(means);
            fullWindow=PlateauAnalysis.summarize(values);
            span=fullWindow.Span;
            stable = drift<=stabilityDegrees && ...
                meanChange<=stabilityDegrees && span<=stabilityDegrees;
            if outputDirection==0 && stable && plan.LevelsUs(index)~=plan.LevelsUs(1)
                outputDirection=AeropendulumOutputSanityPolicy.discover_direction(excursions,movementThreshold);
            end
            movementConfirmed(index)=outputDirection~=0 && all(outputDirection*excursions>=movementThreshold);
            quiet(index)=quiet(index) && stable;
            % Short discovery holds bracket deadzone but do not certify equilibria.
            stable=stable && holdCount>=plan.SamplesPerLevel;
            row = table(plan.Directions(index),plan.LevelsUs(index),abs(mean(values)), ...
                median(pitch(indices)),drift,meanChange,span,stabilityDegrees,stable, ...
                'VariableNames',{'Direction','CommandUs','AngleFromHangingDegrees', ...
                'MedianPitchRadians','MaximumWindowDriftDegrees','WindowMeanRangeDegrees', ...
                'SettledSpanDegrees','StabilityLimitDegrees','Stable'});
            holds = [holds;row]; %#ok<AGROW>
        end
        for direction = ["Ascending","Descending"]
            branch=sortrows(holds(holds.Direction==direction & holds.Stable,:), 'CommandUs');
            signedAngles=outputDirection*rad2deg(branch.MedianPitchRadians-baseline);
            assert(all(signedAngles>=-branch.StabilityLimitDegrees), ...
                'EquilibriumMap:WrongResponseDirection', ...
                '%s settled response crossed hanging against the discovered output direction.',direction);
            lowerBounds=cummax(signedAngles-branch.StabilityLimitDegrees);
            reversal=lowerBounds(1:end-1)>signedAngles(2:end)+branch.StabilityLimitDegrees(2:end);
            assert(~any(reversal),'EquilibriumMap:NonmonotonicResponse', ...
                '%s settled angles decrease as command increases beyond measured noise limits.',direction);
        end
        shift = rad2deg(holds.MedianPitchRadians(end)-baseline);
        referenceStable = holds.Stable(1) && holds.Stable(end) && ...
            abs(shift)<=referenceToleranceDegrees;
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
        measured=sortrows(holds(holds.Direction=="Ascending" & holds.Stable & ...
            holds.CommandUs>=boundary & ...
            holds.AngleFromHangingDegrees<=cfg.safeStep.maximumExcursionFromHangingDegrees,:), 'CommandUs');
        targets = table('Size',[0 6], ...
            'VariableTypes',{'double','double','double','string','string','double'}, ...
            'VariableNames',{'TargetFromHangingDegrees','AscendingCommandUs','DescendingCommandUs', ...
            'AscendingStatus','DescendingStatus','HysteresisCommandDifferenceUs'});
        for index = 1:height(measured)
            target=measured.AngleFromHangingDegrees(index);
            up=measured.CommandUs(index);
            upStatus="Measured ascending hold";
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
            'OutputDirection',outputDirection,'ReturnShiftDegrees',shift,'ReferenceStable',referenceStable,'Deadzone',deadzone);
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
