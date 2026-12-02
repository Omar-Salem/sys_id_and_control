classdef AeropendulumValidationWorkflow < handle
    % Protected physical experiments supplying the shared validation lifecycle.
    properties (Access=private)
        PlantRoot
        RestGuard
        ThrustCalibration
        RepeatabilityPolicy
    end
    methods
        function obj = AeropendulumValidationWorkflow(plantRoot)
        obj.PlantRoot = plantRoot;
        end
        function validate_capture(~,~,~,~)
        % Supply checks remain at the original powered-step/noise/repeatability gates.
        end
        function fields = characterize(obj,state,io)
        cfg = io.Config; protocol = state.Protocol;
        aeropendulumValidation = state;
        io.Stage("SystemDynamics");
        obj.RestGuard = AeropendulumBaselineGuard( ...
            deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees), ...
            cfg.validation.movementDiscovery.maximumRestWaitSeconds,io.Acquire);
        thrustMapPath=fullfile(fileparts(obj.PlantRoot),'thrust_stand','data','thrust_stand_open_loop.mat');
        thrustCalibration=load(thrustMapPath,'thrustMapValidation','deadbandUpperCommandUs','thrustMap','mapTable','cfg','fastEvidence','acquisitionRecords','verificationRecords');
        ThrustStandCalibrationValidation.require_compatible(thrustCalibration,cfg);
        aeropendulumValidation.ThrustCalibration=thrustCalibration.thrustMapValidation;
        io.Save(struct('ThrustCalibration',thrustCalibration.thrustMapValidation));
        commandLimits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        ThrustStandThrustMap.evaluate(commandLimits,thrustCalibration.thrustMap.RequestedVoltageRangeVolts,thrustCalibration.thrustMap);
        assert(all(ThrustStandThrustMap.evaluate(commandLimits(1),thrustCalibration.thrustMap.RequestedVoltageRangeVolts,thrustCalibration.thrustMap)==0), ...
            'Aeropendulum:MotorOffThrust','The calibrated map must measure zero thrust at motor-off.');
        grouped=findgroups(thrustCalibration.mapTable.escPulseWidthUs);
        powered=splitapply(@(thrust,resolution)all(thrust>resolution), ...
            thrustCalibration.mapTable.thrustGrams,thrustCalibration.mapTable.resolutionAllowanceGrams,grouped);
        calibratedCommands=unique(thrustCalibration.mapTable.escPulseWidthUs);
        firstPoweredCommandUs=calibratedCommands(find(powered,1));
        validateattributes(firstPoweredCommandUs,{'numeric'},{'scalar','finite','>=',commandLimits(1),'<=',commandLimits(2)});
        %% Stage 1: discover an accepted powered step, as in open-loop identification.
        dataRoot = fullfile(obj.PlantRoot,'data');
        if ~isfolder(dataRoot)
            mkdir(dataRoot);
        end
        dynamicsPath = fullfile(dataRoot, 'aeropendulum_validation_dynamics.mat');
        save(dynamicsPath, 'cfg');
        [ringdownTrials,mechanics]=AeropendulumRingdown.run(cfg,protocol,dataRoot, ...
            io.ReadInteractive,@(prompt) input(prompt,'s'));
        save(dynamicsPath,'ringdownTrials','mechanics','-append');
        analysis = SystemDynamicsAnalysis(cfg, @(dataset) AeropendulumStepResponseFitter(cfg,mechanics).run(dataset));
        [stepDataset,systemDynamics] = AeropendulumEquilibriumAcquisition.fit_step( ...
            cfg,protocol,obj.RestGuard,dynamicsPath, ...
            io.ReadInteractive,@(dataset) analysis.run(dataset),thrustCalibration.deadbandUpperCommandUs);
        aeropendulumValidation.HangingBaselineRadians = obj.RestGuard.BaselineOutput;
        stepCommandUs = stepDataset.StepCommand;
        assert(stepCommandUs>firstPoweredCommandUs,'Aeropendulum:InsufficientPoweredSpan', ...
            'The accepted step must exceed the first resolved thrust command for powered noise and repeatability excitation.');
        aeropendulumValidation.StepCommandUs = stepCommandUs;
        aeropendulumValidation.SystemDynamics = systemDynamics;
        ThrustStandCalibrationValidation.require_supply_coverage(stepDataset.RawRun,cfg,thrustCalibration.thrustMapValidation);
        currentIndex=find(string({cfg.outputs.name})=="currentMilliamps");
        assert(isscalar(currentIndex),'Aeropendulum:CurrentChannel', ...
            'Exactly one BLDC current channel is required for electrical response validation.');
        electricalDataset=stepDataset;
        electricalDataset.RawRun.y=stepDataset.RawRun.y(:,currentIndex);
        electricalDynamics=BLDCCurrentResponseFitter().run(electricalDataset);
        aeropendulumValidation.ElectricalDynamics=electricalDynamics;
        save(dynamicsPath, 'stepDataset', 'systemDynamics', 'electricalDynamics', 'stepCommandUs', '-append');
        io.Save(struct('SystemDynamics',systemDynamics,'ElectricalDynamics',electricalDynamics,'StepCommandUs',stepCommandUs, ...
            'HangingBaselineRadians',obj.RestGuard.BaselineOutput));

        % Check the accepted step and settled response across powered command levels.
        io.Stage("OutputSanity");
        io.Observe(stepDataset.RawRun);
        acquisition.RunValidator.validate_output_sanity(stepDataset.RawRun,'accepted validation step',cfg,config.SignalConfig.operational_output_indices(cfg));
        baseline=systemDynamics.Output(systemDynamics.TimeSeconds<systemDynamics.StepStartTime);
        baselineLimits=AeropendulumEquilibriumMap.baseline_limits(cfg,baseline);
        outputDirection=AeropendulumOutputSanityPolicy.discover_direction( ...
            systemDynamics.YDelta,baselineLimits.MovementThresholdRadians);
        correctDirection = outputDirection*systemDynamics.Gain>0;
        assert(correctDirection,'OutputSanity:ChecksFailed', ...
            'Measured output direction is unresolved or disagrees with the fitted gain. Evidence saved: %s',dynamicsPath);
        obj.RestGuard.wait(cfg,protocol);
        plan=AeropendulumEquilibriumAcquisition.plan(cfg,systemDynamics,firstPoweredCommandUs);
        sanityPath=fullfile(dataRoot,'aeropendulum_output_sanity.mat');
        save(sanityPath,'cfg','systemDynamics','plan');
        [rawRun,plan,acquisitionStatus]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,systemDynamics,io.ReadInteractive);
        ThrustStandCalibrationValidation.require_supply_coverage(rawRun,cfg,thrustCalibration.thrustMapValidation);
        save(sanityPath,'rawRun','plan','acquisitionStatus','-append');
        assert(~acquisitionStatus.AngleLimitReached,'OutputSanity:ChecksFailed', ...
            'Output sanity stopped: %s. Evidence saved: %s',acquisitionStatus.Reason,sanityPath);
        acquisition.RunValidator.validate_output_sanity(rawRun,'settled output sanity staircase',cfg,config.SignalConfig.operational_output_indices(cfg));
        electricalSanity=BLDCCurrentSanityPolicy.run(rawRun,cfg);
        equilibriumMap=AeropendulumEquilibriumMap.analyze(cfg,plan,rawRun);
        poweredHolds=equilibriumMap.Holds.Direction=="Ascending" & equilibriumMap.Holds.Stable & ...
            equilibriumMap.Holds.CommandUs>=equilibriumMap.Deadzone.BreakawayCommandUs;
        responseObserved=nnz(poweredHolds)>=2 && ...
            range(equilibriumMap.Holds.AngleFromHangingDegrees(poweredHolds))> ...
            rad2deg(equilibriumMap.Deadzone.MovementThresholdRadians);
        checks=struct('ElectricalDeltaPlausible',electricalSanity.Checks.DeltaPlausible, ...
            'CorrectDirection',correctDirection,'ReferenceStable',equilibriumMap.ReferenceStable, ...
            'ResponseObserved',responseObserved,'DeadzoneConfirmed',equilibriumMap.Deadzone.Confirmed);
        aeropendulumValidation.OutputSanity=struct('Passed',all(structfun(@logical,checks)), ...
            'Checks',checks,'OutputDirection',outputDirection,'EquilibriumMap',equilibriumMap, ...
            'ElectricalSanity',electricalSanity);
        outputSanity=aeropendulumValidation.OutputSanity;
        save(sanityPath,'outputSanity','-append');
        io.Save(struct('OutputSanity',outputSanity));
        assert(outputSanity.Passed,'OutputSanity:ChecksFailed', ...
            'Output sanity requires plausible electrical transitions, a stable reference and resolved response across powered levels. Evidence saved: %s',sanityPath);
        fprintf('Output sanity passed: settled filtered response increases with command within measured noise limits.\n');

            obj.ThrustCalibration = thrustCalibration;
            fields = struct('ThrustCalibration',aeropendulumValidation.ThrustCalibration, ...
                'HangingBaselineRadians',aeropendulumValidation.HangingBaselineRadians,'SystemDynamics',systemDynamics, ...
                'ElectricalDynamics',electricalDynamics,'StepCommandUs',stepCommandUs,'OutputSanity',outputSanity);
        end
        function fields = sampling(~,state,io)
        cfg = io.Config;
        aeropendulumValidation = state;
        %% Stage 2: sample-rate checks use the fitted step dynamics.
        io.Stage("SampleRateAudit");
        audit = SampleRateAudit(cfg, SampleRateAudit.settling_references(aeropendulumValidation.SystemDynamics));
        aeropendulumValidation.SampleRateAudit = audit.run();

            fields = struct('SampleRateAudit',aeropendulumValidation.SampleRateAudit);
        end
        function fields = noise(obj,state,io)
        cfg = io.Config; protocol = state.Protocol;
        dataRoot = fullfile(obj.PlantRoot,'data');
        aeropendulumValidation = state;
        %% Stage 3: resolve free-rig noise.
        io.Stage("NoiseProfile");
        noiseAnalysis = NoiseProfileAnalysis( ...
            AeropendulumNoiseProfilePolicy(aeropendulumValidation.SystemDynamics), ...
            cfg,protocol,aeropendulumValidation.SystemDynamics);
        freeNoiseCapture = noiseAnalysis.prepare_adaptive_free_capture( ...
            @(runCfg, runProtocol, dynamics, profile) acquire_noise_hold_from_rest( ...
                obj.RestGuard, runCfg, runProtocol, dynamics, profile,io.ReadInteractive));
        io.Observe(freeNoiseCapture.RawRun);
        noiseProfile = noiseAnalysis.run_free_step(freeNoiseCapture);
        aeropendulumValidation.NoiseProfile = noiseProfile;
        save_noise_profile_result(obj.PlantRoot,cfg,aeropendulumValidation.SystemDynamics,noiseProfile);
        io.Save(struct('NoiseProfile',noiseProfile));


        if ~noiseProfile.SteadyState.Established
            error('NoiseProfile:UnsettledResponse', ...
                ['Noise-profile stationarity failed within the observation bound: %s ' ...
                 'RMS noise amplitude: %s; in-band noise amplitude: %s. ' ...
                 'Review window drift, mean changes and RMS variation before filter design.'], ...
                noiseProfile.SteadyState.Reason, ...
                reporting.StatusText.pass_fail(noiseProfile.Checks.NoiseAmplitudeClean), ...
                reporting.StatusText.pass_fail(noiseProfile.Checks.InBandNoiseClean));
        end

        coveragePolicy=AeropendulumIdentificationPolicy(state.OutputSanity.EquilibriumMap,cfg.safeStep.maximumExcursionFromHangingDegrees);
        validationBounds=coveragePolicy.operating_envelope_limits(cfg,state.SystemDynamics);
        noiseExcitation = TwoToneRepeatabilityPolicy(validationBounds(2), ...
            signals.ActuatorInput.lower_limit(cfg.actuators),validationBounds(1));
        dynamicNoise = NoiseProfileAnalysis.acquire_dynamic( ...
            cfg, protocol, aeropendulumValidation.SystemDynamics, @(runCfg,runProtocol,input,name) obj.RestGuard.acquire(runCfg,runProtocol,input,name), noiseExcitation);
        obj.RepeatabilityPolicy = coveragePolicy;
        noiseProfile.DynamicCapture = dynamicNoise;
        steadyPolicy = measurement_filtering.RecordedStepFilterDesignPolicy(cfg,aeropendulumValidation.SystemDynamics,noiseProfile,find(string({cfg.outputs.name})=="rawPitchAngle",1));
        rawColumn = find(string({cfg.outputs.name}) == "rawPitchAngle", 1);
        operationalPolicy = measurement_filtering.OperationalFilterDesignPolicy( ...
            steadyPolicy, dynamicNoise, rawColumn, cfg.validation.noiseProfile.dynamic.maximumNoiseToResponseSpanRatio);
        operationalEvidence = operationalPolicy.prepare();
        noiseProfile = operationalEvidence.Assessment;
        noiseProfile.FreeCapture = freeNoiseCapture;
        noiseProfile.DynamicCapture = dynamicNoise;
        aeropendulumValidation.NoiseProfile = noiseProfile;
        save_noise_profile_result(obj.PlantRoot,cfg,aeropendulumValidation.SystemDynamics,noiseProfile);
        io.Save(struct('NoiseProfile',noiseProfile));
        fprintf('Operational noise profile clean: %d.\n', noiseProfile.SignalIsClean);

        %% Stage 4: FilterDesign: prepare a replacement only when the measurement is noisy.
        if ~noiseProfile.SignalIsClean
            io.Stage("FilterDesign");
            requirements = struct('SampleRateHz', cfg.mcu.sampleRateHz, ...
                'ProtectedBandUpperHz', 3*max([aeropendulumValidation.SystemDynamics.BandwidthHz, ...
                aeropendulumValidation.SystemDynamics.BandwidthUpperConfidenceHz]), ...
                'NoiseLimits', cfg.validation.noiseProfile);
            policy = operationalPolicy;
            designer = measurement_filtering.MeasurementFilterDesigner(cfg.measurementFilter, requirements, policy);
            filterDesign = designer.run();
            fprintf('\nFilter design %s: %s\n', filterDesign.Status, filterDesign.Reason);
            measurement_filtering.MeasurementFilterDesignReport.print(filterDesign, cfg.measurementFilter, cfg.validation.noiseProfile);
            if filterDesign.RequiresFirmwareValidation
                firmwareRoot = fullfile(fileparts(fileparts(fileparts(obj.PlantRoot))), ...
                    'firmware', 'plants', 'aeropendulum', 'aeropendulum_common');
                filterDesign.FirmwareHeaderPath = measurement_filtering.MeasurementFilterCodeWriter.write( ...
                    fullfile(firmwareRoot, 'src', 'generated_measurement_filter'), ...
                    filterDesign.SecondOrderSections, cfg.mcu.sampleRateHz);
                aeropendulumValidation.RequiresFirmwareValidation = true;
                fprintf('%s order %.0f, LPF cutoff %.2f Hz; notch center %.2f Hz, width %.2f Hz; gain error %.3f dB, phase lag %.2f° (%.4f rad) through %.2f Hz.\n', ...
                    filterDesign.Family, filterDesign.Order, filterDesign.CutoffHz, ...
                    filterDesign.NotchCenterHz, filterDesign.NotchBandwidthHz, filterDesign.GainErrorDb, ...
                    filterDesign.PhaseLagDegrees, deg2rad(filterDesign.PhaseLagDegrees), filterDesign.ProtectedBandUpperHz);
                fprintf('Worst-window replay: RMS %.2f%% of response span; in-band %.2f%%; noise headroom %.1f%% (required %.1f%%).\n', ...
                    100*filterDesign.WorstRmsNoiseRatio, 100*filterDesign.WorstInBandNoiseRatio, ...
                    100*filterDesign.NoiseHeadroomFraction, 100*cfg.measurementFilter.minimumNoiseHeadroomFraction);
                fprintf('Dynamic noise replay: %.2f%% of response span (limit %.2f%%).\n', ...
                    100*filterDesign.Assessment.DynamicMetrics.NoiseRatio, ...
                    100*cfg.validation.noiseProfile.dynamic.maximumNoiseToResponseSpanRatio);
                fprintf('Generated firmware filter: %s\n', filterDesign.FirmwareHeaderPath);
            end
            filterDesign.ArtifactPath = fullfile(dataRoot, 'aeropendulum_filter_design.mat');
            aeropendulumValidation.FilterDesign = filterDesign;
            aeropendulumValidation.RawRuns.NoiseProfile = [{freeNoiseCapture.RawRun};dynamicNoise.RawRuns];
            save(filterDesign.ArtifactPath, 'cfg', 'aeropendulumValidation');
            if filterDesign.RequiresFirmwareValidation
                fprintf('Motor is off. Rebuild and deploy the firmware, then rerun steady and dynamic validation.\n');
                fields = struct('NoiseProfile',noiseProfile,'FilterDesign',filterDesign,'RequiresFirmwareValidation',true);
                io.Save(fields);
                return
            end
        end
        captures = [{freeNoiseCapture.RawRun};dynamicNoise.RawRuns];
        for capture=1:numel(captures)
            ThrustStandCalibrationValidation.require_supply_coverage(captures{capture},cfg,obj.ThrustCalibration.thrustMapValidation);
        end
        io.Save(struct('NoiseProfile',noiseProfile,'FilterDesign',aeropendulumValidation.FilterDesign));
        NoiseProfileAnalysis.require_clean_signal(noiseProfile);

            fields = struct('NoiseProfile',noiseProfile,'FilterDesign',aeropendulumValidation.FilterDesign);
        end
        function fields = repeatability(obj,state,io)
        cfg = io.Config; protocol = state.Protocol;
        aeropendulumValidation = state;
        %% Stage 5: independent repeatability acceptance with fresh captures.
        io.Stage("Repeatability");
        captures = cell(0,1);
        repeatabilityAnalysis = RepeatabilityAnalysis(obj.RepeatabilityPolicy, cfg, protocol, ...
            RepeatabilityAnalysis.settling_timing(aeropendulumValidation.SystemDynamics), @read_repeat);
        aeropendulumValidation.Repeatability = repeatabilityAnalysis.run( ...
            ResultObserver=@retain_repeatability);
        for capture=1:numel(captures)
            ThrustStandCalibrationValidation.require_supply_coverage(captures{capture},cfg,obj.ThrustCalibration.thrustMapValidation);
        end
            fields = struct('Repeatability',aeropendulumValidation.Repeatability);
                function raw = read_repeat(runCfg,runProtocol,commands,name)
                    raw = obj.RestGuard.acquire(runCfg,runProtocol,commands,name);
                    captures{end+1,1} = raw;
                end
                function retain_repeatability(result)
                    save_repeatability_result(obj.PlantRoot,cfg,result);
                    io.Save(struct('Repeatability',result));
                end
        end
        function fields = coverage(~,state,~)
        % The protected sanity staircase already qualified this measured map.
        fields = struct('OutputRange',struct('Passed',state.OutputSanity.Passed, ...
            'Source',"OutputSanity",'EquilibriumMap',state.OutputSanity.EquilibriumMap));
        end
    end
end

function save_repeatability_result(plantRoot, cfg, repeatability)
dataRoot = fullfile(plantRoot, 'data');
if ~isfolder(dataRoot)
    mkdir(dataRoot);
end
artifactPath = fullfile(dataRoot, 'aeropendulum_repeatability.mat');
save(artifactPath, 'cfg', 'repeatability');
fprintf('Saved repeatability captures and diagnostics before the acceptance gate: %s\n', artifactPath);
end

function save_noise_profile_result(plantRoot, cfg, systemDynamics, noiseProfile)
dataRoot = fullfile(plantRoot, 'data');
if ~isfolder(dataRoot)
    mkdir(dataRoot);
end
artifactPath = fullfile(dataRoot, 'aeropendulum_noise_profile.mat');
save(artifactPath, 'cfg', 'systemDynamics', 'noiseProfile');
fprintf('Saved independent noise-profile evidence: %s\n', artifactPath);
end

function capture = acquire_noise_hold_from_rest(restGuard, cfg, protocol, dynamics, profile,readInteractive)
restGuard.wait(cfg, protocol);
capture = NoiseProfileAnalysis.acquire_hold(cfg, protocol, dynamics, profile,readInteractive);
end
