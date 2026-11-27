classdef ThrustStandCalibrationAcquisition
    % Manual scale acquisition with a continuous electrical hardware capture.
    properties (Constant)
        ResolutionToleranceMultiples = 2
        ResolvedThrustUncertaintyMultiples = 3
    end
    methods (Static)
        function record = run_cycles(commands,resolution,io,path,cfg)
        validateattributes(commands,{'numeric'},{'vector','finite','increasing'});
        commands=commands(:);
        assert(numel(commands)>=2,'ThrustMap:InsufficientCommands','At least two command levels are required.');
        cycles=cfg.manualThrustMap.cycles;
        validateattributes(cycles,{'numeric'},{'scalar','integer','positive'});
        % The peak is shared by the up/down legs; the zero starts the next cycle.
        cycleCommands=[commands;flipud(commands(2:end-1))];
        sequence=[repmat(cycleCommands,cycles,1);commands(1)];
        fprintf('%d powered up/down cycles; minimum dwell %.1f s per level.\n', ...
            cycles,cfg.manualThrustMap.settlingTimeSeconds);
        fprintf('Enter a reading only after the scale has settled. Do not tare while powered.\n');
        record=ThrustStandCalibrationAcquisition.run(sequence,resolution,io,path,cfg);
        record.SweepCommandLevels=record.CommandLevels;
        record.SweepThrustGrams=record.ThrustGrams;
        record.SweepUncertaintyGrams=record.UncertaintyGrams;
        record.SweepBusVoltageVolts=record.BusVoltageVolts;
        record.SweepCurrentMilliamps=record.CurrentMilliamps;
        record.Cycles=cell(cycles,1);
        levelsPerCycle=numel(cycleCommands);
        for cycle=1:cycles
            indices=(cycle-1)*levelsPerCycle+(1:levelsPerCycle+1);
            record.Cycles{cycle}=struct('CommandLevels',sequence(indices), ...
                'ThrustGrams',record.SweepThrustGrams(indices), ...
                'UncertaintyGrams',record.SweepUncertaintyGrams(indices));
        end
        record.CommandLevels=commands;
        record.ThrustGrams=zeros(size(commands));
        record.BusVoltageVolts=nan(size(commands));
        record.CurrentMilliamps=nan(size(commands));
        record.UncertaintyGrams=zeros(size(commands));
        record.RepeatabilityStdGrams=zeros(size(commands));
        record.DirectionDifferenceGrams=nan(size(commands));
        stepDirection=[1;sign(diff(sequence))];
        for level=1:numel(commands)
            selected=sequence==commands(level);
            values=record.SweepThrustGrams(selected);
            centre=mean(values);
            record.ThrustGrams(level)=centre;
            measured=record.PairedReadings.EscPulseWidthUs==commands(level);
            assert(any(measured),'ThrustMap:MissingElectricalCapture', ...
                'Every calibrated command needs a real paired thrust/electrical reading.');
            record.BusVoltageVolts(level)=mean(record.PairedReadings.BusVoltageVolts(measured));
            record.CurrentMilliamps(level)=mean(record.PairedReadings.CurrentMilliamps(measured));
            % Envelope retains resolution and observed variability rather than shrinking with repeats.
            record.UncertaintyGrams(level)=max(abs(values-centre)+record.SweepUncertaintyGrams(selected));
            record.RepeatabilityStdGrams(level)=std(values);
            up=record.SweepThrustGrams(selected & stepDirection>0);
            down=record.SweepThrustGrams(selected & stepDirection<0);
            if ~isempty(up) && ~isempty(down)
                record.DirectionDifferenceGrams(level)=mean(up)-mean(down);
            end
        end
        acquisitionRecord=record;
        save(path,'acquisitionRecord','-v7.3');
        end

        function result = run(commands,resolutionGrams,io,path,cfg,options)
        arguments
            commands
            resolutionGrams
            io struct
            path
            cfg struct
            options.MotorOffCommand (1,1) double = NaN
        end
        validateattributes(commands,{'numeric'},{'vector','finite'});
        validateattributes(resolutionGrams,{'numeric'},{'scalar','finite','positive'});
        commands=double(commands(:));
        assert(all(diff(commands)~=0),'ThrustMap:CommandOrder', ...
            'Consecutive commands must differ.');
        settlingSeconds=cfg.manualThrustMap.settlingTimeSeconds;
        validateattributes(settlingSeconds,{'numeric'},{'scalar','finite','positive'});
        off=options.MotorOffCommand;
        if isnan(off), off=min(commands); end
        validateattributes(off,{'numeric'},{'scalar','finite','<=',min(commands)});
        result=struct('Config',cfg,'CommandLevels',commands,'ScaleResolutionGrams',resolutionGrams, ...
            'Attempts',{{}},'ThrustGrams',nan(size(commands)), ...
            'UncertaintyGrams',nan(size(commands)), ...
            'BusVoltageVolts',nan(size(commands)),'CurrentMilliamps',nan(size(commands)), ...
            'Passed',false, ...
            'MotorOffCommand',off,'ReferenceCommandUs',NaN,'ReferenceThrustGrams',NaN, ...
            'ReferenceUncertaintyGrams',NaN,'ReferenceChecks',{{}});
        cleanup=onCleanup(@() finish_acquisition(io));
        persist();
        for level=1:numel(commands)
            if level>1 && commands(level)<commands(level-1) && result.ThrustGrams(level-1)==0
                % Lower commands remain in the map as inferred zeros, without readings.
                result.ThrustGrams(level)=0;
                result.UncertaintyGrams(level)=result.UncertaintyGrams(level-1);
                persist();
                continue
            end
            record=struct('CommandUs',commands(level), ...
                'ReadingsGrams',[], ...
                'ReadingTimesSeconds',[],'Accepted',false,'Reason',"Incomplete");
            result.Attempts{end+1,1}=record;
            recordIndex=numel(result.Attempts);
            fprintf('Level %d/%d, %.0f us.\n',level,numel(commands),commands(level));
            io.SetCommand(commands(level));
            io.Wait(settlingSeconds);
            settledAtSeconds=io.Clock();
            record.SettledAtSeconds=settledAtSeconds;
            record.ReadingsGrams=io.ReadReading(sprintf('%.0f us settled thrust (g)',commands(level)));
            record.ReadingTimesSeconds=io.Clock();
            electrical=io.ReadTelemetry();
            record.Electrical=ThrustStandCalibrationAcquisition.settled_electrical_summary( ...
                electrical,commands(level),settledAtSeconds,record.ReadingTimesSeconds, ...
                cfg.mcu.sampleRateHz);
            record.BusVoltageVolts=record.Electrical.BusVoltageVolts;
            record.CurrentMilliamps=record.Electrical.CurrentMilliamps;
            fprintf('Settled reading context: %.2f V, %.1f mA.\n', ...
                record.BusVoltageVolts,record.CurrentMilliamps);
            update_record();
            [accepted,centre,uncertainty,reason]=ThrustStandCalibrationAcquisition.assess_level(record,resolutionGrams);
            record.MedianGrams=centre;
            record.UncertaintyGrams=uncertainty;
            if accepted && commands(level)==off && centre>ThrustStandCalibrationAcquisition.ResolutionToleranceMultiples*resolutionGrams
                accepted=false;
                reason="Motor-off thrust exceeds the scale-resolution tolerance";
            end
            if accepted && level>1 && sign(commands(level)-commands(level-1))*(centre-result.ThrustGrams(level-1)) < ...
                    -(uncertainty+result.UncertaintyGrams(level-1))
                accepted=false;
                reason="Thrust changed against the command direction beyond the observed uncertainty";
            end
            record.Accepted=accepted;record.Reason=reason;
            update_record();
            if accepted
                result.BusVoltageVolts(level)=record.BusVoltageVolts;
                result.CurrentMilliamps(level)=record.CurrentMilliamps;
                resolvedThrust=centre;
                if centre<=uncertainty, resolvedThrust=0; end
                result.ThrustGrams(level)=resolvedThrust;
                result.UncertaintyGrams(level)=uncertainty;
                persist();
                if level>1 && commands(level)<commands(level-1) && resolvedThrust==0 && commands(level)>off
                    io.SetCommand(off);
                    fprintf('Zero thrust reached at %.0f us; skipping remaining lower levels.\n',commands(level));
                end
                if commands(level)==max(commands) && centre>ThrustStandCalibrationAcquisition.ResolvedThrustUncertaintyMultiples*uncertainty
                    if isnan(result.ReferenceCommandUs)
                        result.ReferenceCommandUs=commands(level);
                        result.ReferenceThrustGrams=resolvedThrust;
                        result.ReferenceUncertaintyGrams=uncertainty;
                    else
                        check=ThrustStandCalibrationValidation.reference_check(result.ReferenceThrustGrams, ...
                            result.ReferenceUncertaintyGrams,resolvedThrust,uncertainty);
                        result.ReferenceChecks{end+1,1}=check;
                        persist();
                    end
                    persist();
                end
            end
            assert(accepted,'ThrustMap:LevelRejected', ...
                'Command %.0f us rejected: %s. Partial readings are saved; the accepted map was not replaced.', ...
                commands(level),reason);
        end
        assert(~isempty(io.ReadTelemetry()),'ThrustMap:MissingElectricalCapture', ...
            'No recorded INA226 telemetry was received.');
        result.Passed=true;
        persist();
        for index=1:numel(result.ReferenceChecks)
            check=result.ReferenceChecks{index};
            fprintf('Peak check %d: %.3f g -> %.3f g; change %.3f g, allowed %.3f g: %s.\n', ...
                index,check.ExpectedGrams,check.MeasuredGrams,check.ChangeGrams, ...
                check.AllowedChangeGrams,char(reporting.StatusText.pass_fail(check.Passed)));
        end

            function persist()
                result.ElectricalTelemetry=io.ReadTelemetry();
                result.PairedReadings=ThrustStandCalibrationAcquisition.paired_readings(result.Attempts);
                acquisitionRecord=result;
                save(path,'acquisitionRecord','-v7.3');
            end
            function finish_acquisition(acquisitionIo)
                try
                    acquisitionIo.SetCommand(off);
                catch failure
                    warning('SYSID:ThrustStandStopCommandFailed','%s',failure.message);
                end
                persist();
            end
            function update_record()
                result.Attempts{recordIndex}=record;
                persist();
            end
        end

        function summary = settled_electrical_summary(telemetry,command,settledAt,enteredAt,sampleRate)
        eligible=find(telemetry.ReceivedAtSeconds<=enteredAt & ...
            telemetry.ReceivedAtSeconds>=settledAt);
        assert(~isempty(eligible),'ThrustMap:MissingSettledElectricalCapture', ...
            'No recorded electrical samples followed the settling dwell.');
        selected=eligible;
        assert(numel(selected)>=2,'ThrustMap:MissingSettledElectricalCapture', ...
            'A settled electrical window is required for every entered thrust reading.');
        values=telemetry(selected,:);
        assert(all(values.EscPulseWidthUs==command),'ThrustMap:ElectricalCommandMismatch', ...
            'The electrical window contains a different applied ESC command.');
        period=1/sampleRate;
        assert(all(diff(values.TimeSeconds)<=2*period), ...
            'ThrustMap:IncompleteSettledElectricalWindow', ...
            'The settled electrical window is incomplete or contains a sampling gap.');
        assert(all(isfinite(values{:,{'BusVoltageVolts','CurrentMilliamps'}}),'all'), ...
            'ThrustMap:InvalidElectricalCapture','Electrical readings must be finite.');
        % The logged channels already contain the sensor's filtered measurements.
        summary=struct('FirstSampleIndex',selected(1),'LastSampleIndex',selected(end), ...
            'WindowStartSeconds',values.TimeSeconds(1),'WindowEndSeconds',values.TimeSeconds(end), ...
            'SampleCount',height(values),'BusVoltageVolts',mean(values.BusVoltageVolts), ...
            'CurrentMilliamps',mean(values.CurrentMilliamps), ...
            'BusVoltageStdVolts',std(values.BusVoltageVolts), ...
            'CurrentStdMilliamps',std(values.CurrentMilliamps));
        end

        function readings = paired_readings(attempts)
        rows=cell(0,1);
        for index=1:numel(attempts)
            reading=attempts{index};
            if ~reading.Accepted, continue; end
            rows{end+1,1}=table(reading.CommandUs,reading.ReadingsGrams, ...
                reading.BusVoltageVolts,reading.CurrentMilliamps,reading.ReadingTimesSeconds, ...
                reading.Electrical.FirstSampleIndex,reading.Electrical.LastSampleIndex, ...
                'VariableNames',{'EscPulseWidthUs','ThrustGrams','BusVoltageVolts', ...
                'CurrentMilliamps','ReadingTimeSeconds','FirstElectricalSample','LastElectricalSample'}); %#ok<AGROW>
        end
        readings=vertcat(rows{:});
        end

        function [passed,centre,uncertainty,reason] = assess_level(record,resolution)
        values=record.ReadingsGrams;
        assert(isscalar(values),'ThrustMap:IncompleteReadings','Expected one settled reading per level.');
        validateattributes(values,{'numeric'},{'vector','finite'});
        centre=median(values);
        uncertainty=resolution;
        limit=ThrustStandCalibrationAcquisition.ResolutionToleranceMultiples*resolution;
        passed=false;
        reason="Reading timestamp is missing or invalid";
        if numel(record.ReadingTimesSeconds)~=numel(values) || any(~isfinite(record.ReadingTimesSeconds))
            return
        end
        reason="Negative thrust exceeds the scale-resolution tolerance";
        if centre < -limit, return; end
        centre=max(0,centre);
        passed=true;
        reason="Measurement and timing checks passed";
        if centre==0, reason="Zero thrust reading"; end
        end
    end
end
