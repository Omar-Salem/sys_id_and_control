classdef ThrustStandCalibrationAcquisition
    % Manual scale acquisition; callbacks allow deterministic hardware-free tests.
    properties (Constant)
        SamplesPerLevel = 3
        MinimumReadingIntervalSeconds = 2
        MaximumAttempts = 3
        MaximumRelativeSpread = .02
        ResolutionToleranceMultiples = 2
    end
    methods (Static)
        function result = run(commands,resolutionGrams,io,path,cfg,options)
        arguments
            commands
            resolutionGrams
            io struct
            path
            cfg struct
            options.MotorOffCommand (1,1) double = NaN
            options.ReferenceEveryLevels (1,1) double {mustBeNonnegative,mustBeInteger} = 0
        end
        validateattributes(commands,{'numeric'},{'vector','finite','increasing'});
        validateattributes(resolutionGrams,{'numeric'},{'scalar','finite','positive'});
        commands=double(commands(:));
        off=options.MotorOffCommand;
        if isnan(off), off=commands(1); end
        validateattributes(off,{'numeric'},{'scalar','finite','<=',min(commands)});
        sinceReference=0;
        cleanup=onCleanup(@() io.SetCommand(off)); %#ok<NASGU>
        result=struct('Config',cfg,'CommandLevels',commands,'ScaleResolutionGrams',resolutionGrams, ...
            'Attempts',{{}},'ThrustGrams',nan(size(commands)), ...
            'UncertaintyGrams',nan(size(commands)),'Passed',false, ...
            'MotorOffCommand',off,'ReferenceCommandUs',NaN,'ReferenceThrustGrams',NaN, ...
            'ReferenceUncertaintyGrams',NaN,'ReferenceChecks',{{}});
        persist();
        for level=1:numel(commands)
            accepted=false;
            for attempt=1:ThrustStandCalibrationAcquisition.MaximumAttempts
                record=struct('CommandUs',commands(level),'Attempt',attempt, ...
                    'ZeroBeforeGrams',NaN,'ZeroAfterGrams',NaN,'ReadingsGrams',[], ...
                    'ReadingTimesSeconds',[],'Accepted',false,'Reason',"Incomplete");
                result.Attempts{end+1,1}=record;
                recordIndex=numel(result.Attempts);
                io.SetCommand(off);
                io.Wait(ThrustStandCalibrationAcquisition.MinimumReadingIntervalSeconds);
                record.ZeroBeforeGrams=io.ReadReading("Motor off: enter the scale reading WITHOUT re-taring (g)");
                update_record();
                tareLimit=ThrustStandCalibrationAcquisition.ResolutionToleranceMultiples*resolutionGrams;
                if abs(record.ZeroBeforeGrams)>tareLimit
                    record.Reason="Motor-off zero exceeds tare tolerance";
                    update_record();
                    fprintf('Retry %.0f us: zero %.3f g exceeds +/-%.3f g.\n',commands(level),record.ZeroBeforeGrams,tareLimit);
                    io.Tare();
                    continue
                end
                fprintf('Level %d/%d, %.0f us; attempt %d/%d.\n',level,numel(commands),commands(level), ...
                    attempt,ThrustStandCalibrationAcquisition.MaximumAttempts);
                io.SetCommand(commands(level));
                for sample=1:ThrustStandCalibrationAcquisition.SamplesPerLevel
                    io.Wait(ThrustStandCalibrationAcquisition.MinimumReadingIntervalSeconds);
                    record.ReadingsGrams(end+1,1)=io.ReadReading(sprintf('%.0f us reading %d/%d (g)', ...
                        commands(level),sample,ThrustStandCalibrationAcquisition.SamplesPerLevel));
                    record.ReadingTimesSeconds(end+1,1)=io.Clock();
                    update_record();
                end
                io.SetCommand(off);
                io.Wait(ThrustStandCalibrationAcquisition.MinimumReadingIntervalSeconds);
                record.ZeroAfterGrams=io.ReadReading("Motor off: enter the scale reading WITHOUT re-taring (g)");
                [accepted,centre,uncertainty,reason]=ThrustStandCalibrationAcquisition.assess_level(record,resolutionGrams);
                record.CorrectedMedianGrams=centre;
                record.UncertaintyGrams=uncertainty;
                if accepted && commands(level)==off && centre>tareLimit
                    accepted=false;
                    reason="Motor-off readings are inconsistent with the tare checks";
                end
                if accepted && level>1 && centre+uncertainty < ...
                        result.ThrustGrams(level-1)-result.UncertaintyGrams(level-1)
                    accepted=false;
                    reason="Thrust decreased beyond the observed uncertainty; repeat this level";
                end
                record.Accepted=accepted;record.Reason=reason;
                update_record();
                if accepted
                    resolvedThrust=centre;
                    if centre<=uncertainty, resolvedThrust=0; end
                    result.ThrustGrams(level)=resolvedThrust;
                    result.UncertaintyGrams(level)=uncertainty;
                    persist();
                    fprintf('Accepted %.0f us: %.3f g; uncertainty budget %.3f g.\n',commands(level),centre,uncertainty);
                    if options.ReferenceEveryLevels>0
                        if isnan(result.ReferenceCommandUs) && resolvedThrust>3*uncertainty
                            result.ReferenceCommandUs=commands(level);
                            result.ReferenceThrustGrams=resolvedThrust;
                            result.ReferenceUncertaintyGrams=uncertainty;
                            sinceReference=0;
                            fprintf('Drift reference selected: %.0f us -> %.3f g.\n',commands(level),resolvedThrust);
                            persist();
                        elseif isfinite(result.ReferenceCommandUs)
                            sinceReference=sinceReference+1;
                            if sinceReference>=options.ReferenceEveryLevels
                                check_reference();
                                sinceReference=0;
                            end
                        end
                    end
                    partial=ThrustStandCalibrationValidation.assess(commands(1:level),result.ThrustGrams(1:level), ...
                        MeasurementResolutionGrams=resolutionGrams);
                    assert(~partial.RepeatedPositivePlateaus,'ThrustMap:CoarseMeasuredResponse', ...
                        'Repeated powered-thrust plateaus detected. Measurements saved; resolve actuator/scale coarseness before continuing.');
                    break
                end
                fprintf('Retry %.0f us: %s\n',commands(level),reason);
                if abs(record.ZeroAfterGrams)>tareLimit || abs(record.ZeroAfterGrams-record.ZeroBeforeGrams)>tareLimit
                    io.Tare();
                end
            end
            assert(accepted,'ThrustMap:LevelRejected', ...
                'Command %.0f us failed after %d attempts. Partial readings are saved; the accepted map was not replaced.', ...
                commands(level),ThrustStandCalibrationAcquisition.MaximumAttempts);
        end
        if options.ReferenceEveryLevels>0
            assert(isfinite(result.ReferenceCommandUs),'ThrustMap:MissingReference', ...
                'No powered command exceeded three uncertainty budgets; a resolved drift reference is required.');
            if sinceReference>0, check_reference(); end
        end
        result.Passed=true;
        persist();

            function check_reference()
                [folder,name]=fileparts(path);
                referencePath=fullfile(folder,[name '_reference.mat']);
                fprintf('Rechecking drift reference %.0f us.\n',result.ReferenceCommandUs);
                try
                    record=ThrustStandCalibrationAcquisition.run(result.ReferenceCommandUs,resolutionGrams,io,referencePath,cfg, ...
                        MotorOffCommand=off);
                catch exception
                    partial=load(referencePath,'acquisitionRecord');
                    result.ReferenceChecks{end+1,1}=struct('Passed',false,'Reason',string(exception.message), ...
                        'Acquisition',partial.acquisitionRecord);
                    persist();
                    rethrow(exception);
                end
                check=ThrustStandCalibrationValidation.reference_check(result.ReferenceThrustGrams, ...
                    result.ReferenceUncertaintyGrams,record.ThrustGrams(1),record.UncertaintyGrams(1));
                check.Acquisition=record;
                result.ReferenceChecks{end+1,1}=check;
                persist();
                fprintf('Reference change %.3f g; allowed %.3f g.\n',check.ChangeGrams,check.AllowedChangeGrams);
                assert(check.Passed,'ThrustMap:ReferenceDrift', ...
                    'Powered reference drift exceeds the combined measurement budgets. Calibration rejected; readings saved.');
            end
            function persist()
                acquisitionRecord=result; %#ok<NASGU>
                save(path,'acquisitionRecord','-v7.3');
            end
            function update_record()
                result.Attempts{recordIndex}=record;
                persist();
            end
        end

        function [passed,centre,uncertainty,reason] = assess_level(record,resolution)
        values=record.ReadingsGrams;
        assert(numel(values)==ThrustStandCalibrationAcquisition.SamplesPerLevel, ...
            'ThrustMap:IncompleteReadings','Three readings are required.');
        validateattributes(values,{'numeric'},{'vector','finite'});
        validateattributes([record.ZeroBeforeGrams record.ZeroAfterGrams],{'numeric'},{'finite'});
        centre=median(values)-mean([record.ZeroBeforeGrams record.ZeroAfterGrams]);
        uncertainty=max(resolution,range(values)/2)+abs(record.ZeroAfterGrams-record.ZeroBeforeGrams)/2;
        limit=ThrustStandCalibrationAcquisition.ResolutionToleranceMultiples*resolution;
        spreadLimit=max(limit,ThrustStandCalibrationAcquisition.MaximumRelativeSpread*abs(centre));
        passed=false;
        reason="Motor-off zero or tare drift exceeds tolerance";
        if max(abs([record.ZeroBeforeGrams record.ZeroAfterGrams]))>limit || ...
                abs(record.ZeroAfterGrams-record.ZeroBeforeGrams)>limit
            return
        end
        reason="Timed readings are missing or too close together";
        if numel(record.ReadingTimesSeconds)~=numel(values) || any(~isfinite(record.ReadingTimesSeconds)) || ...
                any(diff(record.ReadingTimesSeconds)<ThrustStandCalibrationAcquisition.MinimumReadingIntervalSeconds)
            return
        end
        reason=sprintf('Reading spread %.3f g exceeds %.3f g; wait for settling and repeat',range(values),spreadLimit);
        if range(values)>spreadLimit, return; end
        reason="Negative thrust exceeds the scale-resolution tolerance";
        if centre < -limit, return; end
        centre=max(0,centre);
        passed=true;
        reason="Repeated readings, timing and tare checks passed";
        end
    end
end
