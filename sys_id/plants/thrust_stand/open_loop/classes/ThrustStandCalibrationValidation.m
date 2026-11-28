classdef ThrustStandCalibrationValidation
    properties (Constant)
        CalibrationSupplyCount = 3
    end
    methods (Static)
        function plan = supply_plan(cfg)
        range=cfg.manualThrustMap.voltageRangeVolts;
        validateattributes(range,{'numeric'},{'vector','numel',2,'finite','positive','increasing'});
        range=range(:).';
        calibration=linspace(range(1),range(2),ThrustStandCalibrationValidation.CalibrationSupplyCount);
        verification=(calibration(1:end-1)+calibration(2:end))/2;
        targets=sort([calibration verification]);
        edges=[targets(1)-(targets(2)-targets(1))/2, ...
            (targets(1:end-1)+targets(2:end))/2,targets(end)+(targets(end)-targets(end-1))/2];
        plan=struct('TargetsVolts',targets,'CalibrationVoltages',calibration, ...
            'VerificationVoltages',verification,'CalibrationIndices',find(ismember(targets,calibration)), ...
            'CaptureBinsVolts',[edges(1:end-1).',edges(2:end).']);
        end

        function context = fast_context(evidence,index,calibration)
        qualified=evidence.fastValidation(index);
        allBounds=vertcat(evidence.fastValidation.VoltageRangeVolts);
        plan=ThrustStandCalibrationValidation.supply_plan(evidence.cfg);
        bounds=plan.CaptureBinsVolts(index,:);
        requested=evidence.cfg.manualThrustMap.voltageRangeVolts;
        if calibration && index==1
            bounds=[-Inf requested(1)];
        elseif calibration && index==numel(plan.TargetsVolts)
            bounds=[requested(2) Inf];
        elseif ~calibration
            bounds=[max(bounds(1),requested(1)),min(bounds(2),requested(2))];
        end
        coverage=[min(allBounds(:,1)),max(allBounds(:,2))];
        bounds=[max(bounds(1),coverage(1)),min(bounds(2),coverage(2))];
        assert(bounds(1)<=bounds(2),'ThrustStand:VoltageSessionCoverage', ...
            'The requested capture voltage is outside the fast-qualified electrical coverage.');
        context=struct('Passed',qualified.Passed,'Configuration',qualified.Configuration, ...
            'SignalScales',qualified.SignalScales,'ObservationSampleCount',qualified.ObservationSampleCount, ...
            'SettlingTimeSeconds',qualified.SystemDynamics.SettlingTime, ...
            'VoltageRangeVolts',coverage, ...
            'TargetVoltageVolts',qualified.TargetVoltageVolts,'CaptureVoltageBoundsVolts',bounds);
        end
        function check = reference_check(expected,actual,maximumError)
        validateattributes([expected actual],{'numeric'},{'finite','nonnegative'});
        validateattributes(maximumError,{'numeric'},{'scalar','finite','positive'});
        change=abs(actual-expected);
        check=struct('Passed',change<=maximumError,'ExpectedGrams',expected,'MeasuredGrams',actual, ...
            'ChangeGrams',change,'AllowedChangeGrams',maximumError);
        end

        function signature = measurement_configuration(cfg)
        signature=struct('Actuators',cfg.actuators,'Sensor',cfg.ina226, ...
            'SampleRateHz',cfg.mcu.sampleRateHz,'Outputs',cfg.outputs, ...
            'Validation',cfg.validation,'VoltageRangeVolts',cfg.manualThrustMap.voltageRangeVolts);
        end

        function require_fast(evidence,cfg)
        plan=ThrustStandCalibrationValidation.supply_plan(cfg);
        assert(numel(evidence.fastValidation)==numel(plan.TargetsVolts), ...
            'ThrustStand:VoltageQualificationRequired', ...
            'Run fast validation across every configured calibration and held-out voltage.');
        assert(isequal([evidence.fastValidation.TargetVoltageVolts],plan.TargetsVolts), ...
            'ThrustStand:VoltageQualificationChanged','Fast qualification voltage sessions differ from the configured plan.');
        assert(numel(evidence.supplyProbes)==numel(plan.TargetsVolts), ...
            'ThrustStand:SupplyProbeRequired','Each voltage session requires a recorded motor-off supply probe.');
        for index=1:numel(evidence.supplyProbes)
            probe=evidence.supplyProbes{index};
            voltage=mean(double(probe.y(:,1)));
            assert(voltage>=plan.CaptureBinsVolts(index,1) && voltage<=plan.CaptureBinsVolts(index,2), ...
                'ThrustStand:SupplySetting','Recorded motor-off voltage does not match its qualification session.');
        end
        for qualified=evidence.fastValidation
        assert(qualified.Passed, ...
            'ThrustStand:FastValidationRequired','Run run_thrust_stand_validation and pass its fast-stage checks before manual calibration.');
        assert(isscalar(qualified.RawRuns.OutputRange), ...
            'ThrustStand:ContinuousOutputRangeRequired', ...
            'Rerun fast validation: output range requires one continuous, measured-settled staircase.');
        assert(all(qualified.OutputRange.SettlingChecks.Passed), ...
            'ThrustStand:UnsettledOutputRange','Every output-range hold must pass measured settling checks.');
        assert(~isempty(qualified.PoweredRepeatability) && ...
            qualified.PoweredRepeatability.QualificationRequired && ...
            ~any([qualified.RepeatabilityFailures.QualificationRequired]), ...
            'ThrustStand:PoweredValidationRequired', ...
            'Measured-powered repeatability must pass before manual calibration; full-range repeatability is diagnostic.');
        assert(isequal(qualified.Configuration, ...
            ThrustStandCalibrationValidation.measurement_configuration(cfg)), ...
            'ThrustStand:FastConfigurationChanged','Electrical sweep configuration differs; rerun the fast stage.');
        end
        bounds=vertcat(evidence.fastValidation.VoltageRangeVolts);
        requested=cfg.manualThrustMap.voltageRangeVolts;
        assert(min(bounds(:,1))<=requested(1) && max(bounds(:,2))>=requested(2), ...
            'ThrustStand:VoltageCoverage','Measured fast electrical coverage does not include the requested voltage range.');
        end

        function require_electrical_measurements(outputs,cfg)
        assert(size(outputs,2)==numel(cfg.outputs),'ThrustMap:ElectricalChannels','Electrical channel count differs from configuration.');
        acquisition.RunValidator.validate_finite_vector(outputs,'electrical outputs','thrust stand');
        assert(all(outputs(:,1)>0),'ThrustMap:SupplyMissing','Measured ESC bus voltage must be positive.');
        assert(all(abs(outputs(:,2))<=cfg.ina226.maxCurrentAmps*1e3), ...
            'ThrustMap:CurrentCalibrationRange','Current exceeds the configured INA226 calibration range.');
        end

        function plateaus = electrical_plateaus(samples,settings)
        count=settings.minimumConsecutiveWindows;
        validateattributes(count,{'numeric'},{'scalar','integer','>=',2});
        width=floor(size(samples,1)/count);
        assert(width>=NoiseProfilePolicy.MinimumWindowSamples,'ThrustMap:ElectricalWindowTooShort', ...
            'Electrical stationarity needs %d consecutive windows of at least %d logged samples.',count,NoiseProfilePolicy.MinimumWindowSamples);
        samples=samples(end-width*count+1:end,:);
        plateaus=struct('Mean',zeros(count,size(samples,2)),'DriftSpan',zeros(count,size(samples,2)), ...
            'NoiseSigma',zeros(count,size(samples,2)),'DetrendedSigma',zeros(count,size(samples,2)));
        for channel=1:size(samples,2)
            stats=PlateauAnalysis.summarize(reshape(samples(:,channel),width,count));
            plateaus.Mean(:,channel)=stats.Mean.';
            plateaus.DriftSpan(:,channel)=stats.DriftSpan.';
            plateaus.NoiseSigma(:,channel)=stats.RobustSigma.';
            plateaus.DetrendedSigma(:,channel)=stats.DetrendedSigma.';
        end
        end

        function checks = assess_electrical_window(stats,scales,cfg)
        validateattributes(scales,{'numeric'},{'row','numel',2,'finite','nonnegative'});
        settings=cfg.manualThrustMap.electricalQuality;
        validateattributes([settings.maximumDriftFraction,settings.maximumNoiseFraction, ...
            settings.maximumSpreadVariationFraction],{'numeric'},{'row','numel',3,'finite','positive','<',1});
        drift=max(stats.DriftSpan,[],1);
        meanRange=range(stats.Mean,1);
        noise=max(stats.NoiseSigma,[],1);
        noiseRange=range(stats.DetrendedSigma,1);
        driftLimit=settings.maximumDriftFraction*scales;
        noiseLimit=settings.maximumNoiseFraction*scales;
        variationLimit=settings.maximumSpreadVariationFraction*max(mean(stats.DetrendedSigma,1),driftLimit);
        passed=drift<=driftLimit & meanRange<=driftLimit & noise<=noiseLimit & noiseRange<=variationLimit;
        checks=table(string({cfg.outputs.name}).',drift.',meanRange.',noise.',noiseRange.', ...
            driftLimit.',noiseLimit.',variationLimit.',passed.', ...
            'VariableNames',{'Channel','Drift','MeanRange','NoiseSigma','NoiseVariation', ...
            'DriftAndMeanLimit','NoiseLimit','NoiseVariationLimit','Passed'});
        end

        function result = finalize_fast(result,cfg)
        result.Configuration=ThrustStandCalibrationValidation.measurement_configuration(cfg);
        result.SignalScales=[NaN NaN];
        result.ObservationSampleCount=NaN;
        result.VoltageRangeVolts=[NaN NaN];
        result.ElectricalContext=table();
        if ~result.Passed, return; end
        try
            stats=result.NoiseProfile.SegmentStats;
            result.ObservationSampleCount=min([stats.SteadyEndIndex]-[stats.SteadyStartIndex]+1);
            assert(result.ObservationSampleCount>=cfg.manualThrustMap.electricalQuality.minimumConsecutiveWindows*NoiseProfilePolicy.MinimumWindowSamples, ...
                'ThrustStand:ObservationTooShort','Qualified noise windows are too short for the manual electrical guard.');
            rows=cell(numel(stats)+numel(result.OutputRange.DiscoveredInputs),1);
            source=result.RawRuns.NoiseProfile{1};
            for index=1:numel(stats)
                indices=stats(index).SteadyStartIndex:stats(index).SteadyEndIndex;
                rows{index}=ThrustStandCalibrationValidation.voltage_context( ...
                    source,indices,"NoiseProfile",1,cfg);
            end
            for index=1:numel(result.OutputRange.DiscoveredInputs)
                source=result.RawRuns.OutputRange{1};
                first=result.OutputRange.SteadySampleBounds(index,1);
                last=result.OutputRange.SteadySampleBounds(index,2);
                rows{numel(stats)+index}=ThrustStandCalibrationValidation.voltage_context( ...
                    source,first:last,"OutputRange",1,cfg);
            end
            result.ElectricalContext=vertcat(rows{:});
            result.SignalScales=[median(result.ElectricalContext.MeanVoltageVolts),result.NoiseProfile.Metrics.ResponseSpan];
            result.VoltageRangeVolts=[min(result.ElectricalContext.MinimumVoltageVolts),max(result.ElectricalContext.MaximumVoltageVolts)];
        catch failure
            result.Passed=false;
            result.Failure=struct('Identifier',string(failure.identifier),'Message',string(failure.message),'Stage',"ElectricalContext");
        end
        end

        function row = voltage_context(raw,indices,stage,runIndex,cfg)
        voltageIndex=find(string({cfg.outputs.name})=="busVoltageVolts");
        voltage=double(raw.y(indices,voltageIndex));
        stats=PlateauAnalysis.summarize(voltage);
        row=table(stage,runIndex,indices(1),indices(end),double(raw.u(indices(end))), ...
            mean(voltage),min(voltage),max(voltage),stats.RobustSigma,stats.DriftSpan, ...
            'VariableNames',{'Stage','Run','FirstSampleIndex','LastSampleIndex','CommandUs', ...
            'MeanVoltageVolts','MinimumVoltageVolts','MaximumVoltageVolts','NoiseSigmaVolts','DriftVolts'});
        end

        function validation = assess_repeatability(record)
        limit=record.Config.manualThrustMap.maximumThrustErrorGrams;
        readings=record.PairedReadings;
        levels=record.CommandLevels;
        rows=cell(numel(levels),1);
        for index=1:numel(levels)
            selected=readings.EscPulseWidthUs==levels(index);
            values=readings.ThrustGrams(selected);directions=readings.Direction(selected);
            assert(numel(values)>=record.Config.manualThrustMap.cycles,'ThrustMap:InsufficientRepeats', ...
                'Every command requires the configured number of actual scale readings.');
            centre=record.ThrustGrams(index);
            deviation=max(abs(values-centre));
            up=values(directions>0);down=values(directions<0);
            repeatedRange=max(splitapply(@range,values,findgroups(directions)));
            both=~isempty(up) && ~isempty(down);
            directionDifference=NaN;
            directionPassed=both || levels(index)==min(levels) || levels(index)==max(levels);
            if both
                directionDifference=abs(mean(up)-mean(down));
                directionPassed=directionDifference<=limit;
            end
            passed=deviation<=limit && repeatedRange<=limit && directionPassed;
            rows{index}=table(levels(index),numel(values),deviation,repeatedRange,both,directionDifference,limit,passed, ...
                'VariableNames',{'CommandUs','Readings','MaximumMapDeviationGrams','WithinDirectionRangeGrams', ...
                'BothDirectionsObserved','DirectionDifferenceGrams','MaximumThrustErrorGrams','Passed'});
        end
        checks=vertcat(rows{:});
        validation=struct('Passed',all(checks.Passed),'Checks',checks,'MaximumThrustErrorGrams',limit, ...
            'Interpretation',"Measured repeatability and direction agreement use a fixed error limit; observed scatter never increases it. " + ...
            "Turnaround endpoints need not have both approach directions. Scale absolute accuracy remains unverified.");
        end

        function require_compatible(calibration,cfg)
        assert(calibration.thrustMapValidation.Passed && all(structfun(@(value)value,calibration.thrustMapValidation.Checks)), ...
            'ThrustMap:NotQualified','The static map must pass every acquisition, electrical, repeatability and independent-verification gate.');
        source=calibration.cfg;
        ThrustStandCalibrationValidation.require_fast(calibration.fastEvidence,source);
        plan=ThrustStandCalibrationValidation.supply_plan(source);
        assert(numel(calibration.acquisitionRecords)==numel(plan.CalibrationVoltages) && ...
            numel(calibration.verificationRecords)==numel(plan.TargetsVolts) && ...
            all(cellfun(@(record)record.Passed,calibration.verificationRecords)), ...
            'ThrustMap:VoltageVerificationRequired','Every calibration and held-out voltage needs independent manual verification.');
        assert(isequal(calibration.thrustMap.RequestedVoltageRangeVolts,source.manualThrustMap.voltageRangeVolts(:).') && ...
            calibration.thrustMap.CommonVoltageRangeVolts(1)<=source.manualThrustMap.voltageRangeVolts(1) && ...
            calibration.thrustMap.CommonVoltageRangeVolts(2)>=source.manualThrustMap.voltageRangeVolts(2), ...
            'ThrustMap:VoltageCoverage','The accepted command/voltage map must cover the configured operating-voltage range.');
        assert(isequal(source.actuators,cfg.actuators) && isequal(source.ina226,cfg.ina226) && ...
            source.mcu.sampleRateHz==cfg.mcu.sampleRateHz, ...
            'ThrustMap:ConfigurationMismatch','Actuator limits, electrical calibration or sample rate differ from the accepted thrust map.');
        assert(calibration.thrustMapValidation.MaximumThrustErrorGrams==source.manualThrustMap.maximumThrustErrorGrams, ...
            'ThrustMap:ErrorLimitMismatch','The accepted map and its saved acceptance limit differ.');
        assert(all(calibration.mapTable.observedEnvelopeGrams<= ...
            calibration.thrustMapValidation.MaximumThrustErrorGrams+calibration.mapTable.resolutionAllowanceGrams), ...
            'ThrustMap:VariabilityEnvelope','Recorded map variability exceeds its accepted fixed error budget.');
        end

        function require_supply_coverage(raw,cfg,validation)
        powered=double(raw.u(:,1))>signals.ActuatorInput.lower_limit(cfg.actuators);
        if ~any(powered), return; end
        voltageIndex=find(string({cfg.outputs.name})=="busVoltageVolts");
        assert(isscalar(voltageIndex),'ThrustMap:VoltageChannel','A measured bus-voltage channel is required.');
        voltage=double(raw.y(powered,voltageIndex));
        bounds=validation.VoltageRangeVolts;
        assert(all(isfinite(voltage)) && all(voltage>=bounds(1) & voltage<=bounds(2)), ...
            'ThrustMap:SupplyOutsideCalibration', ...
            'Powered supply voltage is outside recorded thrust-calibration coverage [%.4g, %.4g] V. Recalibrate under these conditions.',bounds(1),bounds(2));
        end

        function result = assess(commands,thrust,options)
        arguments
            commands
            thrust
            options.MeasurementResolutionGrams (1,1) double {mustBeNonnegative,mustBeFinite} = 0
        end
        validateattributes(commands,{'numeric'},{'vector','finite','increasing','nonempty'});
        validateattributes(thrust,{'numeric'},{'vector','finite','nonnegative','numel',numel(commands)});
        commands=double(commands(:));thrust=double(thrust(:));
        tolerance=max(options.MeasurementResolutionGrams,32*eps(max(1,max(thrust))));
        starts=1;
        for k=2:numel(thrust)
            if abs(thrust(k)-thrust(starts(end)))>tolerance
                starts(end+1,1)=k;
            end
        end
        ends=[starts(2:end)-1;numel(thrust)];
        count=ends-starts+1;
        % Report observed powered plateaus, including terminal saturation.
        % Equal readings do not identify the ESC's internal command quantum.
        plateau=thrust(starts)>tolerance & count>=2;
        positivePlateaus=table(commands(starts(plateau)),commands(ends(plateau)), ...
            count(plateau),thrust(starts(plateau)), ...
            'VariableNames',{'StartCommandUs','EndCommandUs','CommandLevels','ThrustGrams'});
        powered=sort(thrust(thrust>tolerance));
        resolvedLevels=zeros(0,1);
        for value=powered'
            if isempty(resolvedLevels) || value-resolvedLevels(end)>tolerance
                resolvedLevels(end+1,1)=value; %#ok<AGROW>
            end
        end
        usable=numel(resolvedLevels)>=3;
        reason="Powered response has usable measured levels.";
        if ~usable, reason="Fewer than three positive thrust levels separated by more than the scale resolution; powered response is unresolved."; end
        result=struct('Reason',reason,'Passed',usable,'UsablePoweredResponse',usable, ...
            'PositivePlateaus',positivePlateaus,'ResolvedPoweredThrustGrams',resolvedLevels, ...
            'CommandSpacingUs',diff(commands),'MeasurementResolutionGrams',options.MeasurementResolutionGrams, ...
            'Interpretation',"Observed plateaus may reflect the ESC response, scale resolution or measurement variability. " + ...
                "Calibration command spacing does not identify an ESC command quantum or guarantee a thrust increase at intermediate commands.");
        end
    end
end
