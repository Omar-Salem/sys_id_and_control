classdef AeropendulumEquilibriumRefinement
    methods (Static)
        function plan = probe_plan(cfg,dynamics,approach,command)
        plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics);
        off=signals.ActuatorInput.lower_limit(cfg.actuators);
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(approach>off && command>approach && command<=limits(2), ...
            'EquilibriumRefinement:CommandRange','Probe must approach upward within configured ESC bounds.');
        descending=(command-AeropendulumEquilibriumMap.settings().commandStepUs: ...
            -AeropendulumEquilibriumMap.settings().commandStepUs:approach)';
        plan.LevelsUs=[off;approach;command;descending;off];
        plan.Directions=["Baseline";"Ascending";"Ascending";repmat("Descending",numel(descending),1);"Return"];
        plan.Commands=signals.StaircaseInput.build(cfg.actuators,plan.LevelsUs,plan.SamplesPerLevel);
        plan.ExpectedSeconds=numel(plan.Commands)/cfg.mcu.sampleRateHz;
        plan.CommandBoundsUs=[approach command];
        end

        function evidence = run(cfg,protocol,dynamics,evidence,path,acquireRun)
        arguments
            cfg struct
            protocol struct
            dynamics struct
            evidence struct
            path
            acquireRun (1,1) function_handle = @AeropendulumEquilibriumRefinement.acquire_probe
        end
        assert(evidence.Result.ReferenceStable && evidence.Result.Deadzone.Confirmed, ...
            'EquilibriumRefinement:InvalidMap','Refinement requires a stable hanging reference and confirmed deadzone.');
        settings=AeropendulumEquilibriumMap.settings();
        signature=struct('Mcu',cfg.mcu,'Actuators',cfg.actuators,'Outputs',cfg.outputs, ...
            'Dynamics',dynamics,'MaximumExcursion',cfg.safeStep.maximumExcursionFromHangingDegrees, ...
            'OriginalHolds',evidence.Result.Holds,'OriginalTargets',evidence.Result.Targets, ...
             'Sources',{{fileread(mfilename('fullpath')+".m"), ...
                fileread(which('AeropendulumEquilibriumMap')), ...
                fileread(which('AeropendulumEquilibriumAcquisition')), ...
                fileread(which('signals.StaircaseInput')),fileread(which('PlateauAnalysis'))}});
        attempts=cell(0,1);
        if isfile(path)
            saved=load(path,'signature','evidence','attempts');
            assert(isequaln(saved.signature,signature),'EquilibriumRefinement:StaleCheckpoint', ...
                'Refinement checkpoint does not match the saved map, measurement configuration or source.');
            evidence=saved.evidence;attempts=saved.attempts;
        end
        save(path,'cfg','dynamics','signature','evidence','attempts');
        targets=evidence.Result.Targets;
        missing=find(isnan(targets.AscendingCommandUs) & ...
            targets.TargetFromHangingDegrees<=cfg.safeStep.maximumExcursionFromHangingDegrees);
        for row=missing(:).'
            target=targets.TargetFromHangingDegrees(row);
            previous=cellfun(@(a) a.TargetDegrees==target,attempts);
            for attempt=sum(previous)+1:8
                holds=evidence.Result.Holds;
                branch=sortrows(holds(holds.Direction=="Ascending",:),'CommandUs');
                lower=branch(branch.Stable & branch.AngleFromHangingDegrees<target,:);
                assert(~isempty(lower),'EquilibriumRefinement:NoBracket','No stable ascending hold below %.1f ° (%.4f rad).',target,deg2rad(target));
                lower=lower(end,:);
                upper=branch(branch.CommandUs>lower.CommandUs & branch.AngleFromHangingDegrees>target,:);
                assert(~isempty(upper),'EquilibriumRefinement:NoBracket', ...
                    'No measured upper command bracket for %.1f ° (%.4f rad); refinement will not extrapolate.',target,deg2rad(target));
                upper=upper(1,:);
                candidates=(floor(lower.CommandUs)+1:ceil(upper.CommandUs)-1)';
                tested=cellfun(@(a) a.CommandUs,attempts(previous));
                candidates=setdiff(candidates,tested);
                assert(~isempty(candidates),'EquilibriumRefinement:ResolutionLimit', ...
                    'No untested integer command remains for %.1f ° (%.4f rad). Review saved refinement captures.',target,deg2rad(target));
                estimate=interp1([lower.AngleFromHangingDegrees upper.AngleFromHangingDegrees], ...
                    [lower.CommandUs upper.CommandUs],target);
                [~,nearest]=min(abs(candidates-estimate));command=candidates(nearest);
                plan=AeropendulumEquilibriumRefinement.probe_plan(cfg,dynamics,lower.CommandUs,command);
                fprintf('Confirm %.1f ° (%.4f rad): ascending approach %.0f -> %.0f us (attempt %d/8).\n', ...
                    target,deg2rad(target),lower.CommandUs,command,attempt);
                [raw,actual,status]=acquireRun(cfg,protocol,plan,dynamics);
                entry=struct('TargetDegrees',target,'CommandUs',command,'RawRun',raw, ...
                    'Plan',actual,'Status',status,'Result',[]);
                attempts{end+1,1}=entry;
                % Persist raw evidence before any response check can reject it.
                save(path,'attempts','-append');
                assert(~status.AngleLimitReached,'EquilibriumRefinement:CaptureRejected', ...
                    'Refinement stopped on an invalid measurement. Evidence saved.');
                acquisition.RunValidator.validate_acquisition(raw,actual.Commands,protocol,cfg.mcu.sampleRateHz,'target refinement');
                trial=AeropendulumEquilibriumMap.analyze(cfg,actual,raw);
                attempts{end}.Result=trial;
                save(path,'attempts','-append');
                referenceShift=rad2deg(trial.BaselinePitchRadians-evidence.Result.BaselinePitchRadians);
                assert(trial.ReferenceStable && abs(referenceShift)<=rad2deg(evidence.Result.Deadzone.MovementThresholdRadians), ...
                    'EquilibriumRefinement:ReferenceShift','Hanging reference changed; do not combine the maps. Evidence saved.');
                output=double(signals.RunData.primary_output(raw));
                peak=max(rad2deg(abs(output-trial.BaselinePitchRadians)));
                assert(peak<cfg.safeStep.maximumExcursionFromHangingDegrees, ...
                    'EquilibriumRefinement:ExcursionReached','Probe reached the excursion limit. Evidence saved; target remains unconfirmed.');
                measured=trial.Holds(trial.Holds.Direction=="Ascending" & trial.Holds.CommandUs==command,:);
                assert(height(measured)==1,'EquilibriumRefinement:IncompleteProbe','No complete target probe was captured.');
                % Combine angles relative to each verified hanging baseline.
                measured.MedianPitchRadians=evidence.Result.BaselinePitchRadians-deg2rad(measured.AngleFromHangingDegrees);
                evidence.Result.Holds=[evidence.Result.Holds;measured];
                confirmed=measured.Stable && abs(measured.AngleFromHangingDegrees-target)<=settings.targetToleranceDegrees;
                if confirmed
                    evidence.Result.Targets.AscendingCommandUs(row)=command;
                    evidence.Result.Targets.AscendingStatus(row)="Confirmed targeted hold";
                    evidence.Result.Targets.HysteresisCommandDifferenceUs(row)= ...
                        command-evidence.Result.Targets.DescendingCommandUs(row);
                    fprintf('Confirmed %.1f ° (%.4f rad): %.0f us -> %.2f ° (%.4f rad).\n', ...
                        target,deg2rad(target),command,measured.AngleFromHangingDegrees,deg2rad(measured.AngleFromHangingDegrees));
                end
                evidence.RefinementAttempts=attempts;
                save(path,'evidence','attempts','-append');
                if confirmed, break; end
                previous=cellfun(@(a) a.TargetDegrees==target,attempts);
            end
            assert(isfinite(evidence.Result.Targets.AscendingCommandUs(row)), ...
                'EquilibriumRefinement:UnconfirmedTarget','Target %.1f ° (%.4f rad) remains unconfirmed after eight probes.',target,deg2rad(target));
        end
        end
    end
    methods (Static,Access=private)
        function [raw,plan,status] = acquire_probe(cfg,protocol,plan,dynamics)
        guard=acquisition.BaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds);
        guard.wait(cfg,protocol);
        [raw,plan,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics);
        end
    end
end
