classdef ThrustStandCalibrationAcquisition
    % Manual scale acquisition with a continuous electrical hardware capture.
    properties (Constant)
        ResolvedThrustResolutionMultiples = 3
    end
    methods (Static)
        function levels = command_levels(actuatorCfg, lower, upper, increment)
        validateattributes(increment,{'numeric'},{'scalar','integer','positive','finite'});
        levels=(lower:increment:upper).';
        if isempty(levels) || levels(end)<upper
            levels(end+1,1)=upper;
        end
        levels=unique(signals.ActuatorInput.cast_actuator_input_values(actuatorCfg,levels),'stable');
        assert(numel(levels)>=2,'SYSID:InsufficientThrustMapCommands', ...
            'The configured ESC range must contain at least two command levels.');
        end

        function record = run_cycles(commands,resolution,path,cfg,fastValidation)
        validateattributes(commands,{'numeric'},{'vector','finite','increasing'});
        commands=commands(:);
        assert(numel(commands)>=2,'ThrustMap:InsufficientCommands','At least two command levels are required.');
        cycles=cfg.manualThrustMap.cycles;
        validateattributes(cycles,{'numeric'},{'scalar','integer','positive'});
        % The peak is shared by the up/down legs; the zero starts the next cycle.
        cycleCommands=[commands;flipud(commands(2:end-1))];
        sequence=[repmat(cycleCommands,cycles,1);commands(1)];
        fprintf('%d powered up/down cycles; minimum dwell %.1f s per level.\n', ...
            cycles,max(cfg.manualThrustMap.settlingTimeSeconds,fastValidation.SettlingTimeSeconds));
        fprintf('Enter a reading only after the scale has settled. Do not tare while powered.\n');
        record=ThrustStandCalibrationAcquisition.run(sequence,resolution,path,cfg,signals.ActuatorInput.lower_limit(cfg.actuators),fastValidation);
        record.SweepCommandLevels=record.CommandLevels;
        record.SweepThrustGrams=record.ThrustGrams;
        record.SweepResolutionAllowanceGrams=record.ResolutionAllowanceGrams;
        record.SweepBusVoltageVolts=record.BusVoltageVolts;
        record.SweepCurrentMilliamps=record.CurrentMilliamps;
        record.Cycles=cell(cycles,1);
        levelsPerCycle=numel(cycleCommands);
        for cycle=1:cycles
            indices=(cycle-1)*levelsPerCycle+(1:levelsPerCycle+1);
            record.Cycles{cycle}=struct('CommandLevels',sequence(indices), ...
                'ThrustGrams',record.SweepThrustGrams(indices), ...
                'ResolutionAllowanceGrams',record.SweepResolutionAllowanceGrams(indices));
        end
        record.CommandLevels=commands;
        record.ThrustGrams=zeros(size(commands));
        record.BusVoltageVolts=nan(size(commands));
        record.CurrentMilliamps=nan(size(commands));
        record.ResolutionAllowanceGrams=zeros(size(commands));
        record.RepeatabilityStdGrams=zeros(size(commands));
        record.DirectionDifferenceGrams=nan(size(commands));
        record.ObservedEnvelopeGrams=nan(size(commands));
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
            record.ResolutionAllowanceGrams(level)=resolution;
            measuredValues=record.PairedReadings.ThrustGrams(measured);
            record.ObservedEnvelopeGrams(level)=max(abs(measuredValues-centre))+resolution;
            record.RepeatabilityStdGrams(level)=std(measuredValues);
            up=record.PairedReadings.ThrustGrams(measured & record.PairedReadings.Direction>0);
            down=record.PairedReadings.ThrustGrams(measured & record.PairedReadings.Direction<0);
            if ~isempty(up) && ~isempty(down)
                record.DirectionDifferenceGrams(level)=mean(up)-mean(down);
            end
        end
        record.Repeatability=ThrustStandCalibrationValidation.assess_repeatability(record);
        record.Passed=record.Passed && record.Repeatability.Passed;
        acquisitionRecord=record;
        save(path,'acquisitionRecord','-v7.3');
        assert(record.Passed,'ThrustMap:CalibrationQuality', ...
            'Electrical stationarity, repeatability or direction agreement failed. Full evidence is saved.');
        end

        function result = run(commands,resolutionGrams,path,cfg,off,fastValidation)
        assert(fastValidation.Passed && ...
            isequal(fastValidation.Configuration, ...
            ThrustStandCalibrationValidation.measurement_configuration(cfg)), ...
            'ThrustStand:FastValidationRequired','A passed matching fast qualification is required.');
        validateattributes(commands,{'numeric'},{'vector','finite'});
        validateattributes(resolutionGrams,{'numeric'},{'scalar','finite','positive'});
        commands=double(commands(:));
        assert(all(diff(commands)~=0),'ThrustMap:CommandOrder','Consecutive commands must differ.');
        maximumError=cfg.manualThrustMap.maximumThrustErrorGrams;
        validateattributes(maximumError,{'numeric'},{'scalar','positive','finite','>=',resolutionGrams});
        settlingSeconds=max(cfg.manualThrustMap.settlingTimeSeconds,fastValidation.SettlingTimeSeconds);
        validateattributes(settlingSeconds,{'numeric'},{'scalar','finite','positive'});
        validateattributes(off,{'numeric'},{'scalar','finite','<=',min(commands)});
        result=struct('Config',cfg,'CommandLevels',commands,'ScaleResolutionGrams',resolutionGrams, ...
            'FastValidation',fastValidation,'AcquisitionValidated',false,'Attempts',{{}},'ThrustGrams',nan(size(commands)), ...
            'ResolutionAllowanceGrams',nan(size(commands)), ...
            'BusVoltageVolts',nan(size(commands)),'CurrentMilliamps',nan(size(commands)), ...
            'Passed',false,'MotorOffCommand',off,'ReferenceCommandUs',NaN,'ReferenceThrustGrams',NaN, ...
            'ReferenceChecks',{{}},'ScaleAccuracyEstablished',false, ...
            'MeasurementInterpretation',"Resolution allowance and observed repeatability; absolute scale accuracy is unverified");
        protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
        panel=figure('Name','Manual thrust reading','NumberTitle','off', ...
            'CloseRequestFcn',@(source,~) setappdata(source,'Cancelled',true));
        setappdata(panel,'Cancelled',false);
        setappdata(panel,'EnteredValue',struct('Value',NaN,'TimeSeconds',NaN));
        label=uicontrol(panel,'Style','text','Units','normalized','Position',[.1 .65 .8 .2]);
        entry=uicontrol(panel,'Style','edit','Units','normalized','Position',[.1 .4 .5 .15], ...
            'String','','Enable','off');
        submit=uicontrol(panel,'Style','pushbutton','Units','normalized','Position',[.65 .4 .25 .15], ...
            'String','Record (g)','Enable','off', ...
            'Callback',@(~,~) ThrustStandCalibrationAcquisition.submit_reading(panel,entry));
        emptyRun=struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,numel(cfg.outputs)));
        set(panel,'UserData',struct('Result',result,'RawRun',emptyRun));
        cleanup=onCleanup(@() ThrustStandCalibrationAcquisition.finish_capture(panel,path));
        level=1;requested=commands(level);processed=0;ready=false;
        set(label,'String',sprintf('%.0f us: waiting for the applied command and dwell',requested));
        raw=acquisition.Firmware.read_interactive_hardware_run( ...
            cfg.mcu,protocol,requested,double(intmax('uint32')),protocol.preResponseCommandSampleCount, ...
            @command,@observe,@(~) off,'manual static thrust readings',@(~,~) [],CloseOnStop=true);
        acquisition.RunValidator.validate_acquisition(raw,raw.requestedInput,protocol,cfg.mcu.sampleRateHz,'manual thrust readings');
        ThrustStandCalibrationValidation.require_electrical_measurements(raw.y,cfg);
        ThrustStandCalibrationValidation.require_supply_coverage(raw,cfg,fastValidation);
        result.AcquisitionValidated=true;
        result.ElectricalTelemetry=ThrustStandCalibrationAcquisition.electrical_telemetry(raw);
        result.RawRun=raw;
        result.PairedReadings=ThrustStandCalibrationAcquisition.paired_readings(result.Attempts);
        result.Passed=level>numel(commands);
        set(panel,'UserData',struct('Result',result,'RawRun',raw));
        assert(result.Passed,'SYSID:ManualThrustMapCancelled','Calibration stopped; partial readings are saved.');

            function value=command(~)
                value=requested;
            end

            function stop=observe(run)
                set(panel,'UserData',struct('Result',result,'RawRun',run));
                stop=getappdata(panel,'Cancelled');
                if stop || isempty(run.t), return; end
                n=numel(run.t);
                if n==processed, return; end
                ThrustStandCalibrationValidation.require_electrical_measurements(run.y(processed+1:n,:),cfg);
                processed=n;
                if level>numel(commands)
                    stop=double(run.u(end))==off;
                    return
                end
                if double(run.u(end))~=requested, return; end
                lastOther=find(double(run.u(:))~=requested,1,'last');
                first=1;
                if ~isempty(lastOther), first=lastOther+1; end
                time=signals.RunData.elapsed_time_seconds(run.t);
                settledAt=time(first)+settlingSeconds;
                if nnz(time>=settledAt)<2 || n-first+1<fastValidation.ObservationSampleCount, return; end
                qualityFirst=n-fastValidation.ObservationSampleCount+1;
                stats=ThrustStandCalibrationValidation.electrical_plateaus(double(run.y(qualityFirst:n,:)),cfg.manualThrustMap.electricalQuality);
                quality=ThrustStandCalibrationValidation.assess_electrical_window(stats,fastValidation.SignalScales,cfg);
                voltage=mean(double(run.y(qualityFirst:n,1)));
                bounds=fastValidation.CaptureVoltageBoundsVolts;
                voltageAccepted=voltage>=bounds(1) && voltage<=bounds(2);
                stable=all(quality.Passed) && voltageAccepted;
                entered=getappdata(panel,'EnteredValue');
                if ~stable
                    set(label,'String',sprintf('%.0f us: measured %.3f V; capture needs %.3g..%.3g V and stable V/I. Adjust the source as needed.',requested,voltage,bounds));
                    set(entry,'Enable','off');set(submit,'Enable','off');ready=false;
                    if ~isfinite(entered.Value), return; end
                end
                if ~ready && stable
                    set(label,'String',sprintf('Level %d/%d, %.0f us, %.3f V: enter settled thrust in grams',level,numel(commands),requested,voltage));
                    set(entry,'Enable','on');set(submit,'Enable','on');ready=true;
                end
                value=entered.Value;
                if ~isfinite(value), return; end
                setappdata(panel,'EnteredValue',struct('Value',NaN,'TimeSeconds',NaN));
                direction=1;
                if level>1, direction=sign(requested-commands(level-1)); end
                record=struct('CommandUs',requested,'ReadingsGrams',value,'Direction',direction, ...
                    'ReadingTimesSeconds',entered.TimeSeconds,'SettledAtSeconds',settledAt, ...
                    'Accepted',false,'Reason',"Electrical checks incomplete");
                recordIndex=numel(result.Attempts)+1;
                result.Attempts{recordIndex,1}=record;
                set(panel,'UserData',struct('Result',result,'RawRun',run));
                electrical=ThrustStandCalibrationAcquisition.electrical_telemetry(run);
                summary=ThrustStandCalibrationAcquisition.settled_electrical_summary( ...
                    electrical,requested,settledAt,entered.TimeSeconds,cfg,fastValidation);
                record.Electrical=summary;record.BusVoltageVolts=summary.BusVoltageVolts;
                record.CurrentMilliamps=summary.CurrentMilliamps;
                [accepted,centre,resolutionAllowance,reason]=ThrustStandCalibrationAcquisition.assess_level(record,resolutionGrams,maximumError);
                if accepted && requested==off && centre>maximumError
                    accepted=false;reason="Motor-off thrust exceeds the configured thrust error limit";
                end
                if accepted && level>1 && sign(requested-commands(level-1))*(centre-result.ThrustGrams(level-1)) < ...
                        -maximumError
                    accepted=false;reason="Thrust changed against the command direction beyond the configured thrust error limit";
                end
                record.MedianGrams=centre;record.ResolutionAllowanceGrams=resolutionAllowance;
                record.Accepted=accepted;record.Reason=reason;
                result.Attempts{recordIndex,1}=record;
                if accepted
                    result.BusVoltageVolts(level)=summary.BusVoltageVolts;
                    result.CurrentMilliamps(level)=summary.CurrentMilliamps;
                    resolved=centre;
                    if centre<=resolutionAllowance, resolved=0; end
                    result.ThrustGrams(level)=resolved;result.ResolutionAllowanceGrams(level)=resolutionAllowance;
                    if requested==max(commands) && centre>ThrustStandCalibrationAcquisition.ResolvedThrustResolutionMultiples*resolutionAllowance
                        if isnan(result.ReferenceCommandUs)
                            result.ReferenceCommandUs=requested;result.ReferenceThrustGrams=resolved;
                        else
                            result.ReferenceChecks{end+1,1}=ThrustStandCalibrationValidation.reference_check( ...
                                result.ReferenceThrustGrams,resolved,maximumError);
                        end
                    end
                end
                set(panel,'UserData',struct('Result',result,'RawRun',run));
                ThrustStandCalibrationAcquisition.persist_capture(panel,path);
                assert(accepted,'ThrustMap:LevelRejected', ...
                    'Command %.0f us rejected: %s. Partial readings are saved.',requested,reason);
                assert(all(cellfun(@(check)check.Passed,result.ReferenceChecks)), ...
                    'ThrustMap:ReferenceDrift','Powered reference drift exceeded the fixed thrust error limit. Measurements are saved.');
                fprintf('%.0f us: %.3f g, %.2f V, %.1f mA.\n',requested,centre,summary.BusVoltageVolts,summary.CurrentMilliamps);
                level=level+1;
                requested=off;
                if level<=numel(commands), requested=commands(level); end
                ready=false;set(entry,'String','','Enable','off');set(submit,'Enable','off');
                set(label,'String',sprintf('%.0f us: waiting for the applied command and dwell',requested));
                set(panel,'UserData',struct('Result',result,'RawRun',run));
            end
        end

        function submit_reading(panel,entry)
        state=get(panel,'UserData');
        if isempty(state.RawRun.t), return; end
        time=signals.RunData.elapsed_time_seconds(state.RawRun.t);
        setappdata(panel,'EnteredValue',struct('Value',str2double(get(entry,'String')), ...
            'TimeSeconds',time(end)));
        end

        function telemetry = electrical_telemetry(raw)
        telemetry=table(signals.RunData.elapsed_time_seconds(raw.t),raw.t(:),double(raw.u(:)), ...
            double(raw.y(:,1)),double(raw.y(:,2)), ...
            'VariableNames',{'TimeSeconds','TimestampUs','EscPulseWidthUs','BusVoltageVolts','CurrentMilliamps'});
        end

        function persist_capture(panel,path)
        state=get(panel,'UserData');
        acquisitionRecord=state.Result;
        acquisitionRecord.RawRun=state.RawRun;
        if isempty(state.RawRun.t)
            acquisitionRecord.ElectricalTelemetry=table();
        else
            acquisitionRecord.ElectricalTelemetry=ThrustStandCalibrationAcquisition.electrical_telemetry(state.RawRun);
        end
        acquisitionRecord.PairedReadings=ThrustStandCalibrationAcquisition.paired_readings(acquisitionRecord.Attempts);
        save(path,'acquisitionRecord','-v7.3');
        end

        function finish_capture(panel,path)
        ThrustStandCalibrationAcquisition.persist_capture(panel,path);
        delete(panel);
        end

        function summary = settled_electrical_summary(telemetry,command,settledAt,enteredAt,cfg,fastValidation)
        eligible=find(telemetry.TimeSeconds<=enteredAt & ...
            telemetry.TimeSeconds>=settledAt);
        assert(~isempty(eligible),'ThrustMap:MissingSettledElectricalCapture', ...
            'No recorded electrical samples followed the settling dwell.');
        selected=eligible;
        assert(numel(selected)>=2,'ThrustMap:MissingSettledElectricalCapture', ...
            'A measured post-dwell electrical interval is required before entry.');
        selected=selected(max(1,numel(selected)-fastValidation.ObservationSampleCount+1):end);
        values=telemetry(selected,:);
        assert(all(values.EscPulseWidthUs==command),'ThrustMap:ElectricalCommandMismatch', ...
            'The electrical window contains a different applied ESC command.');
        ThrustStandCalibrationValidation.require_electrical_measurements( ...
            values{:,{'BusVoltageVolts','CurrentMilliamps'}},cfg);
        qualityLast=selected(end);qualityFirst=qualityLast-fastValidation.ObservationSampleCount+1;
        assert(qualityFirst>=1,'ThrustMap:ElectricalWindowTooShort','Insufficient observed electrical history.');
        qualityValues=telemetry(qualityFirst:qualityLast,:);
        assert(all(qualityValues.EscPulseWidthUs==command),'ThrustMap:ElectricalCommandMismatch', ...
            'The stability window must contain only the current command.');
        stats=ThrustStandCalibrationValidation.electrical_plateaus( ...
            qualityValues{:,{'BusVoltageVolts','CurrentMilliamps'}},cfg.manualThrustMap.electricalQuality);
        quality=ThrustStandCalibrationValidation.assess_electrical_window(stats,fastValidation.SignalScales,cfg);
        assert(all(quality.Passed),'ThrustMap:ElectricalConditionsChanged','Electrical stability failed at thrust entry.');
        voltage=mean(values.BusVoltageVolts);
        bounds=fastValidation.CaptureVoltageBoundsVolts;
        assert(voltage>=bounds(1) && voltage<=bounds(2),'ThrustMap:VoltageSession', ...
            'Measured voltage at the thrust entry is outside this capture session.');
        % The logged channels already contain the sensor's filtered measurements.
        summary=struct('FirstSampleIndex',selected(1),'LastSampleIndex',selected(end), ...
            'WindowStartSeconds',values.TimeSeconds(1),'WindowEndSeconds',values.TimeSeconds(end), ...
            'SampleCount',height(values),'BusVoltageVolts',mean(values.BusVoltageVolts), ...
            'CurrentMilliamps',mean(values.CurrentMilliamps), ...
            'BusVoltageStdVolts',std(values.BusVoltageVolts), ...
            'CurrentStdMilliamps',std(values.CurrentMilliamps), ...
            'MinimumVoltageVolts',min(values.BusVoltageVolts),'MaximumVoltageVolts',max(values.BusVoltageVolts), ...
            'QualityFirstSampleIndex',qualityFirst,'QualityLastSampleIndex',qualityLast, ...
            'Plateaus',stats,'Quality',quality);
        end

        function readings = paired_readings(attempts)
        rows=cell(0,1);
        for index=1:numel(attempts)
            reading=attempts{index};
            if ~reading.Accepted, continue; end
            rows{end+1,1}=table(reading.CommandUs,reading.ReadingsGrams, ...
                reading.BusVoltageVolts,reading.CurrentMilliamps,reading.ReadingTimesSeconds, ...
                reading.Electrical.FirstSampleIndex,reading.Electrical.LastSampleIndex,reading.Direction, ...
                'VariableNames',{'EscPulseWidthUs','ThrustGrams','BusVoltageVolts', ...
                'CurrentMilliamps','ReadingTimeSeconds','FirstElectricalSample','LastElectricalSample','Direction'}); %#ok<AGROW>
        end
        readings=vertcat(rows{:});
        end

        function [passed,centre,resolutionAllowance,reason] = assess_level(record,resolution,maximumError)
        values=record.ReadingsGrams;
        assert(isscalar(values),'ThrustMap:IncompleteReadings','Expected one settled reading per level.');
        validateattributes(values,{'numeric'},{'vector','finite'});
        centre=median(values);
        resolutionAllowance=resolution;
        limit=maximumError;
        passed=false;
        reason="Reading timestamp is missing or invalid";
        if numel(record.ReadingTimesSeconds)~=numel(values) || any(~isfinite(record.ReadingTimesSeconds))
            return
        end
        reason="Negative thrust exceeds the configured thrust error limit";
        if centre < -limit, return; end
        centre=max(0,centre);
        passed=true;
        reason="Measurement and timing checks passed";
        if centre==0, reason="Zero thrust reading"; end
        end
    end
end
