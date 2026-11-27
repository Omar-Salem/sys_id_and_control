classdef ThrustStandCalibrationAcquisition
    % Manual scale acquisition with a continuous electrical hardware capture.
    properties (Constant)
        ResolutionToleranceMultiples = 2
        ResolvedThrustUncertaintyMultiples = 3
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

        function record = run_cycles(commands,resolution,path,cfg)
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
        record=ThrustStandCalibrationAcquisition.run(sequence,resolution,path,cfg,signals.ActuatorInput.lower_limit(cfg.actuators));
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

        function result = run(commands,resolutionGrams,path,cfg,off)
        validateattributes(commands,{'numeric'},{'vector','finite'});
        validateattributes(resolutionGrams,{'numeric'},{'scalar','finite','positive'});
        commands=double(commands(:));
        assert(all(diff(commands)~=0),'ThrustMap:CommandOrder','Consecutive commands must differ.');
        settlingSeconds=cfg.manualThrustMap.settlingTimeSeconds;
        validateattributes(settlingSeconds,{'numeric'},{'scalar','finite','positive'});
        validateattributes(off,{'numeric'},{'scalar','finite','<=',min(commands)});
        result=struct('Config',cfg,'CommandLevels',commands,'ScaleResolutionGrams',resolutionGrams, ...
            'Attempts',{{}},'ThrustGrams',nan(size(commands)), ...
            'UncertaintyGrams',nan(size(commands)), ...
            'BusVoltageVolts',nan(size(commands)),'CurrentMilliamps',nan(size(commands)), ...
            'Passed',false,'MotorOffCommand',off,'ReferenceCommandUs',NaN,'ReferenceThrustGrams',NaN, ...
            'ReferenceUncertaintyGrams',NaN,'ReferenceChecks',{{}});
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
                assert(all(isfinite(run.y(processed+1:n,:)),'all'), ...
                    'ThrustMap:InvalidElectricalCapture','INA226 measurements must be finite.');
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
                if nnz(time>=settledAt)<2, return; end
                if ~ready
                    set(label,'String',sprintf('Level %d/%d, %.0f us: enter settled thrust in grams',level,numel(commands),requested));
                    set(entry,'Enable','on');set(submit,'Enable','on');ready=true;
                end
                entered=getappdata(panel,'EnteredValue');
                value=entered.Value;
                if ~isfinite(value), return; end
                setappdata(panel,'EnteredValue',struct('Value',NaN,'TimeSeconds',NaN));
                electrical=ThrustStandCalibrationAcquisition.electrical_telemetry(run);
                summary=ThrustStandCalibrationAcquisition.settled_electrical_summary( ...
                    electrical,requested,settledAt,entered.TimeSeconds,cfg.mcu.sampleRateHz);
                record=struct('CommandUs',requested,'ReadingsGrams',value, ...
                    'ReadingTimesSeconds',entered.TimeSeconds,'SettledAtSeconds',settledAt, ...
                    'Electrical',summary,'BusVoltageVolts',summary.BusVoltageVolts, ...
                    'CurrentMilliamps',summary.CurrentMilliamps,'Accepted',false,'Reason',"Incomplete");
                [accepted,centre,uncertainty,reason]=ThrustStandCalibrationAcquisition.assess_level(record,resolutionGrams);
                if accepted && requested==off && centre>ThrustStandCalibrationAcquisition.ResolutionToleranceMultiples*resolutionGrams
                    accepted=false;reason="Motor-off thrust exceeds the scale-resolution tolerance";
                end
                if accepted && level>1 && sign(requested-commands(level-1))*(centre-result.ThrustGrams(level-1)) < ...
                        -(uncertainty+result.UncertaintyGrams(level-1))
                    accepted=false;reason="Thrust changed against the command direction beyond the observed uncertainty";
                end
                record.MedianGrams=centre;record.UncertaintyGrams=uncertainty;
                record.Accepted=accepted;record.Reason=reason;
                result.Attempts{end+1,1}=record;
                if accepted
                    result.BusVoltageVolts(level)=summary.BusVoltageVolts;
                    result.CurrentMilliamps(level)=summary.CurrentMilliamps;
                    resolved=centre;
                    if centre<=uncertainty, resolved=0; end
                    result.ThrustGrams(level)=resolved;result.UncertaintyGrams(level)=uncertainty;
                    if requested==max(commands) && centre>ThrustStandCalibrationAcquisition.ResolvedThrustUncertaintyMultiples*uncertainty
                        if isnan(result.ReferenceCommandUs)
                            result.ReferenceCommandUs=requested;result.ReferenceThrustGrams=resolved;
                            result.ReferenceUncertaintyGrams=uncertainty;
                        else
                            result.ReferenceChecks{end+1,1}=ThrustStandCalibrationValidation.reference_check( ...
                                result.ReferenceThrustGrams,result.ReferenceUncertaintyGrams,resolved,uncertainty);
                        end
                    end
                end
                set(panel,'UserData',struct('Result',result,'RawRun',run));
                ThrustStandCalibrationAcquisition.persist_capture(panel,path);
                assert(accepted,'ThrustMap:LevelRejected', ...
                    'Command %.0f us rejected: %s. Partial readings are saved.',requested,reason);
                fprintf('%.0f us: %.3f g, %.2f V, %.1f mA.\n',requested,centre,summary.BusVoltageVolts,summary.CurrentMilliamps);
                level=level+1;
                while level<=numel(commands) && commands(level)<commands(level-1) && result.ThrustGrams(level-1)==0
                    result.ThrustGrams(level)=0;
                    result.UncertaintyGrams(level)=result.UncertaintyGrams(level-1);
                    level=level+1;
                end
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

        function summary = settled_electrical_summary(telemetry,command,settledAt,enteredAt,sampleRate)
        eligible=find(telemetry.TimeSeconds<=enteredAt & ...
            telemetry.TimeSeconds>=settledAt);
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
