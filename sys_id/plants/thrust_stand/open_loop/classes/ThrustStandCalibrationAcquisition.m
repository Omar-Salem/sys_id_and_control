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
                    'ReadingsGrams',[], ...
                    'ReadingTimesSeconds',[],'Accepted',false,'Reason',"Incomplete");
                result.Attempts{end+1,1}=record;
                recordIndex=numel(result.Attempts);
                fprintf('Level %d/%d, %.0f us; attempt %d/%d.\n',level,numel(commands),commands(level), ...
                    attempt,ThrustStandCalibrationAcquisition.MaximumAttempts);
                for sample=1:ThrustStandCalibrationAcquisition.SamplesPerLevel
                    io.SetCommand(commands(level));
                    io.Wait(ThrustStandCalibrationAcquisition.MinimumReadingIntervalSeconds);
                    record.ReadingsGrams(end+1,1)=io.ReadReading(sprintf('%.0f us reading %d/%d (g)', ...
                        commands(level),sample,ThrustStandCalibrationAcquisition.SamplesPerLevel));
                    record.ReadingTimesSeconds(end+1,1)=io.Clock();
                    update_record();
                    io.SetCommand(off);
                    if record.ReadingsGrams(end)~=0, io.Tare(); end
                    if sample==1 && record.ReadingsGrams(1)==0, break; end
                end
                io.SetCommand(off);
                [accepted,centre,uncertainty,reason]=ThrustStandCalibrationAcquisition.assess_level(record,resolutionGrams);
                record.MedianGrams=centre;
                record.UncertaintyGrams=uncertainty;
                if accepted && commands(level)==off && centre>ThrustStandCalibrationAcquisition.ResolutionToleranceMultiples*resolutionGrams
                    accepted=false;
                    reason="Motor-off thrust exceeds the scale-resolution tolerance";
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
                    if options.ReferenceEveryLevels>0
                        if isnan(result.ReferenceCommandUs) && ...
                                ThrustStandCalibrationAcquisition.is_reference_candidate(commands,result.ThrustGrams, ...
                                level,record.ReadingsGrams,uncertainty)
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
            end
            assert(accepted,'ThrustMap:LevelRejected', ...
                'Command %.0f us failed after %d attempts. Partial readings are saved; the accepted map was not replaced.', ...
                commands(level),ThrustStandCalibrationAcquisition.MaximumAttempts);
        end
        if options.ReferenceEveryLevels>0
            assert(isfinite(result.ReferenceCommandUs),'ThrustMap:MissingReference', ...
                'No reliable reference was measured in the upper half of the active command range; all reference readings must exceed three uncertainty budgets.');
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

        function eligible = is_reference_candidate(commands,thrust,level,readings,uncertainty)
        firstPositive=find(thrust(1:level)>0,1);
        eligible=false;
        if isempty(firstPositive), return; end
        activeStart=commands(firstPositive);
        minimumCommand=activeStart+(commands(end)-activeStart)/2;
        eligible=commands(level)>=minimumCommand && ...
            numel(readings)==ThrustStandCalibrationAcquisition.SamplesPerLevel && ...
            all(readings>3*uncertainty);
        end

        function [passed,centre,uncertainty,reason] = assess_level(record,resolution)
        values=record.ReadingsGrams;
        singleZero=isscalar(values) && values==0;
        assert(singleZero || numel(values)==ThrustStandCalibrationAcquisition.SamplesPerLevel, ...
            'ThrustMap:IncompleteReadings','Three readings are required unless the first reading is zero.');
        validateattributes(values,{'numeric'},{'vector','finite'});
        centre=median(values);
        uncertainty=max(resolution,range(values)/2);
        limit=ThrustStandCalibrationAcquisition.ResolutionToleranceMultiples*resolution;
        spreadLimit=max(limit,ThrustStandCalibrationAcquisition.MaximumRelativeSpread*abs(centre));
        passed=false;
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
        reason="Repeated readings and timing checks passed";
        if singleZero, reason="Zero reading; repeat measurements skipped"; end
        end
    end
end
