classdef TorqueExperiment
    properties (Constant, Access = private)
        PwmPercentages = [25 50 75 100]
        RepeatCount = 5
        GravityMetersPerSecondSquared = 9.80665
        MaxRunSeconds = 10
        MaxLiftRevolutions = 5
        ResetToleranceRevolutions = 0.05
        TerminalFlatConfidence = 2.5
        SteadyStdMargin = 3.0
        StoppedVelocityPercentile = 99
        ProtocolSchemaId = 1396855857
        ProtocolSampleByteCount = 18
        RequestMagic = 1398362422
        ResponseMagic = 1398362678
        ProtocolVersion = 2
        EndianMarker = 16909060
        RequestHeaderByteCount = 20
        ResponseHeaderByteCount = 20
        InitialCommandPrimeCount = 128
        CommandChunkSampleCount = 128
        ResultReadByteCount = 4096
    end

    properties (Access = private)
        Config
        PlantRoot
        Protocol
        MassesKg
        WheelRadiusM
        CountsPerRevolution
        MinimumEvidenceSampleCount
        MaxSampleCount
        MaxLiftEncoderCounts
        ResetToleranceEncoderCounts
    end

    methods
        function obj = TorqueExperiment(cfg, plantRoot, experimentSetup)
        arguments
            cfg
            plantRoot string
            experimentSetup struct
        end

        obj.Config = cfg;
        obj.PlantRoot = plantRoot;
        obj.Protocol = obj.build_protocol(cfg.actuator);
        obj.MassesKg = obj.read_masses_kg(experimentSetup);
        obj.WheelRadiusM = obj.read_wheel_radius_m(experimentSetup);
        obj.CountsPerRevolution = obj.read_counts_per_revolution(cfg);
        obj.MinimumEvidenceSampleCount = obj.calculate_minimum_evidence_sample_count();
        obj.MaxSampleCount = ceil(obj.MaxRunSeconds * cfg.mcu.sampleRateHz);
        obj.MaxLiftEncoderCounts = ...
            obj.MaxLiftRevolutions * obj.CountsPerRevolution;
        obj.ResetToleranceEncoderCounts = max(1, ...
            obj.ResetToleranceRevolutions * obj.CountsPerRevolution);
        end

        function result = run(obj)
        outputFolder = obj.prepare_output_folder();
        fprintf("Self-balancing torque experiment output: %s\n", outputFolder);

        [zeroRun, zeroStats, noLoadRows, tierCalibration, noLoadRawRuns] = ...
            obj.load_or_acquire_baseline(outputFolder);
        [loadedRows, resetRows, tierCalibration, loadedRawRuns, resetRawRuns] = ...
            obj.run_loaded_torque(zeroStats, tierCalibration);

        torqueResults = obj.rows_to_table([noLoadRows; loadedRows]);
        resetResults = obj.rows_to_table(resetRows);
        rawRuns = [ ...
            obj.make_raw_run_log_entry("zero_probe", zeroRun.Name, zeroRun)
            noLoadRawRuns
            loadedRawRuns
            resetRawRuns];
        calibration = struct( ...
            "ZeroProbe", zeroStats, ...
            "SignedPwmTiers", tierCalibration);

        outputPaths = obj.write_outputs( ...
            outputFolder, ...
            torqueResults, ...
            resetResults, ...
            rawRuns, ...
            calibration);

        result = struct( ...
            "TorqueResults", torqueResults, ...
            "ResetResults", resetResults, ...
            "RawRuns", rawRuns, ...
            "Calibration", calibration, ...
            "OutputFolder", outputFolder, ...
            "OutputPaths", outputPaths);
        end
    end

    methods (Access = private)
        function [zeroRun, zeroStats, noLoadRows, tierCalibration, noLoadRawRuns] = ...
                load_or_acquire_baseline(obj, outputFolder)
        cachePath = obj.baseline_cache_path(outputFolder);

        if isfile(cachePath)
            cachedData = load(cachePath, "baseline");
            baseline = cachedData.baseline;

            if obj.baseline_cache_matches(baseline.Metadata)
                fprintf("Loaded baseline cache     : %s\n", cachePath);
                zeroRun = baseline.ZeroRun;
                zeroStats = baseline.ZeroStats;
                noLoadRows = baseline.NoLoadRows;
                tierCalibration = baseline.TierCalibration;
                noLoadRawRuns = baseline.NoLoadRawRuns;
                return
            end

            fprintf("Baseline cache mismatch   : reacquiring zero/no-load baseline.\n");
        end

        [zeroRun, zeroStats, noLoadRows, tierCalibration, noLoadRawRuns] = ...
            obj.acquire_baseline();
        obj.save_baseline_cache( ...
            cachePath, ...
            zeroRun, ...
            zeroStats, ...
            noLoadRows, ...
            tierCalibration, ...
            noLoadRawRuns);
        end

        function [zeroRun, zeroStats, noLoadRows, tierCalibration, noLoadRawRuns] = ...
                acquire_baseline(obj)
        input("Remove the load/string from the wheel, then press Enter.", "s");
        fprintf( ...
            "Zero velocity probe: acquiring %.2f s at 0 %s (%.0f samples).\n", ...
            obj.MaxRunSeconds, ...
            obj.Config.actuator.units, ...
            obj.MaxSampleCount);
        zeroRun = obj.acquire_fixed_run(0, "zero velocity probe");
        fprintf( ...
            "Zero velocity probe: received %.0f samples; learning stopped velocity threshold.\n", ...
            numel(zeroRun.VelocityRadPerSec));
        zeroStats = obj.analyze_zero_probe(zeroRun);

        [noLoadRows, tierCalibration, noLoadRawRuns] = ...
            obj.run_no_load_friction(zeroStats);
        end

        function save_baseline_cache( ...
                obj, cachePath, zeroRun, zeroStats, noLoadRows, ...
                tierCalibration, noLoadRawRuns)
        baseline = struct( ...
            "Metadata", obj.build_baseline_metadata(), ...
            "ZeroRun", zeroRun, ...
            "ZeroStats", zeroStats, ...
            "NoLoadRows", noLoadRows, ...
            "TierCalibration", tierCalibration, ...
            "NoLoadRawRuns", noLoadRawRuns);
        save(cachePath, "baseline");
        fprintf("Saved baseline cache      : %s\n", cachePath);
        end

        function matches = baseline_cache_matches(obj, metadata)
        matches = isequaln(metadata, obj.build_baseline_metadata());
        end

        function metadata = build_baseline_metadata(obj)
        metadata = struct( ...
            "Version", 1, ...
            "SampleRateHz", obj.Config.mcu.sampleRateHz, ...
            "MaxRunSeconds", obj.MaxRunSeconds, ...
            "PwmPercentages", obj.PwmPercentages, ...
            "RepeatCount", obj.RepeatCount, ...
            "TerminalFlatConfidence", obj.TerminalFlatConfidence, ...
            "SteadyStdMargin", obj.SteadyStdMargin, ...
            "StoppedVelocityPercentile", obj.StoppedVelocityPercentile, ...
            "MinimumEvidenceSampleCount", obj.MinimumEvidenceSampleCount, ...
            "ActuatorDataType", string(obj.Config.actuator.dataType), ...
            "ActuatorLowerLimit", obj.Config.actuator.lowerLimit, ...
            "ActuatorUpperLimit", obj.Config.actuator.upperLimit, ...
            "CountsPerRevolution", obj.CountsPerRevolution, ...
            "ProtocolSchemaId", obj.ProtocolSchemaId, ...
            "ProtocolSampleByteCount", obj.ProtocolSampleByteCount);
        end

        function cachePath = baseline_cache_path(~, outputFolder)
        cachePath = string(fullfile( ...
            outputFolder, ...
            "self_balancing_torque_baseline.mat"));
        end

        function [rows, tierCalibration, rawRuns] = run_no_load_friction(obj, zeroStats)
        rows = obj.empty_result_rows();
        rawRuns = obj.empty_raw_run_log();
        tiers = obj.build_signed_pwm_tiers();
        tierCalibration = obj.empty_tier_calibration(numel(tiers));

        fprintf("\nNo-load friction probe\n");
        for tierIndex = 1:numel(tiers)
            tier = tiers(tierIndex);
            repeatAnalyses = obj.empty_analysis_rows();

            for repeatIndex = 1:obj.RepeatCount
                runName = sprintf( ...
                    "no-load %+.0f%% repeat %.0f", ...
                    tier.SignedPwmPercent, ...
                    repeatIndex);
                run = obj.acquire_fixed_run(tier.PwmCommand, runName);
                rawRuns(end + 1, 1) = obj.make_raw_run_log_entry( ...
                    "no_load", ...
                    runName, ...
                    run);
                analysis = obj.analyze_terminal_steady_run(run);
                isStall = obj.is_stopped_velocity( ...
                    analysis.SteadyVelocityMean, ...
                    zeroStats);

                repeatAnalyses(end + 1, 1) = analysis;
                rows(end + 1, 1) = obj.make_result_row( ...
                    "no_load", ...
                    runName, ...
                    0, ...
                    tier, ...
                    repeatIndex, ...
                    run, ...
                    analysis, ...
                    "command_vector_complete", ...
                    isStall);

                obj.print_run_summary(runName, rows(end));
            end

            tierCalibration(tierIndex) = obj.build_tier_calibration( ...
                tier, ...
                repeatAnalyses, ...
                zeroStats);
        end
        end

        function [loadedRows, resetRows, tierCalibration, loadedRawRuns, resetRawRuns] = ...
                run_loaded_torque(obj, zeroStats, tierCalibration)
        loadedRows = obj.empty_result_rows();
        resetRows = obj.empty_result_rows();
        loadedRawRuns = obj.empty_raw_run_log();
        resetRawRuns = obj.empty_raw_run_log();
        loadedMasses = obj.MassesKg(obj.MassesKg > 0);

        if isempty(loadedMasses)
            fprintf("\nNo positive masses configured; loaded torque stage skipped.\n");
            return
        end

        fprintf("\nLoaded torque experiment\n");
        fprintf("Load engagement gate      : loaded plateau must occur after the no-load baseline window and differ from that PWM tier's baseline.\n");
        for massIndex = 1:numel(loadedMasses)
            massKg = loadedMasses(massIndex);
            prompt = sprintf( ...
                "Attach %.9g kg at the start position, then press Enter.", ...
                massKg);
            input(prompt, "s");

            for tierIndex = 1:numel(tierCalibration)
                if tierCalibration(tierIndex).Blocked
                    obj.print_blocked_tier(tierCalibration(tierIndex), massKg);
                    continue
                end

                tier = obj.tier_from_calibration(tierCalibration(tierIndex));

                for repeatIndex = 1:obj.RepeatCount
                    runName = sprintf( ...
                        "loaded %.9g kg %+.0f%% repeat %.0f", ...
                        massKg, ...
                        tier.SignedPwmPercent, ...
                        repeatIndex);
                    stopRule = @(run) obj.evaluate_loaded_stop( ...
                        run, ...
                        zeroStats, ...
                        tierCalibration(tierIndex));
                    run = obj.acquire_run_until( ...
                        tier.PwmCommand, ...
                        runName, ...
                        stopRule);
                    loadedRawRuns(end + 1, 1) = obj.make_raw_run_log_entry( ...
                        "loaded", ...
                        runName, ...
                        run);
                    analysis = obj.analyze_terminal_steady_run(run);
                    isStall = run.StopReason == "stall";

                    loadedRows(end + 1, 1) = obj.make_result_row( ...
                        "loaded", ...
                        runName, ...
                        massKg, ...
                        tier, ...
                        repeatIndex, ...
                        run, ...
                        analysis, ...
                        run.StopReason, ...
                        isStall);
                    loadedRows(end) = obj.add_load_engagement_metrics( ...
                        loadedRows(end), ...
                        analysis, ...
                        tierCalibration(tierIndex));
                    obj.print_run_summary(runName, loadedRows(end));

                    if isStall
                        tierCalibration(tierIndex).Blocked = true;
                        tierCalibration(tierIndex).BlockedAtMassKg = massKg;
                        fprintf( ...
                            "  Stall detected; blocking %+.0f%% for heavier masses.\n", ...
                            tier.SignedPwmPercent);
                    end

                    [resetRow, resetRunLog] = obj.reset_after_measurement( ...
                        run, ...
                        tier, ...
                        massKg, ...
                        repeatIndex);
                    if ~isempty(resetRow)
                        resetRows(end + 1, 1) = resetRow;
                        resetRawRuns(end + 1, 1) = resetRunLog;
                    end

                    if run.StopReason ~= "steady_state"
                        break
                    end
                end
            end
        end
        end

        function [resetRow, resetRunLog] = ...
                reset_after_measurement(obj, run, tier, massKg, repeatIndex)
        resetRow = [];
        resetRunLog = [];
        liftEncoderCounts = obj.calculate_encoder_delta(run);

        if abs(liftEncoderCounts) <= obj.ResetToleranceEncoderCounts
            return
        end

        resetTier = tier;
        resetTier.Direction = -tier.Direction;
        resetTier.SignedPwmPercent = -tier.SignedPwmPercent;
        resetTier.PwmCommand = -tier.PwmCommand;

        resetRunName = sprintf( ...
            "reset after %.9g kg %+.0f%% repeat %.0f", ...
            massKg, ...
            tier.SignedPwmPercent, ...
            repeatIndex);
        resetTargetCounts = -liftEncoderCounts;
        stopRule = @(resetRun) obj.evaluate_reset_stop( ...
            resetRun, ...
            resetTargetCounts);
        resetRun = obj.acquire_run_until( ...
            resetTier.PwmCommand, ...
            resetRunName, ...
            stopRule);
        resetRunLog = obj.make_raw_run_log_entry( ...
            "reset", ...
            resetRunName, ...
            resetRun);
        resetAnalysis = obj.analyze_terminal_steady_run(resetRun);
        resetRow = obj.make_result_row( ...
            "reset", ...
            resetRunName, ...
            massKg, ...
            resetTier, ...
            repeatIndex, ...
            resetRun, ...
            resetAnalysis, ...
            resetRun.StopReason, ...
            false);

        if resetRun.StopReason ~= "reset_complete"
            input( ...
                "Automatic reset did not complete cleanly. Return the load to the start position, then press Enter.", ...
                "s");
        end
        end

        function run = acquire_fixed_run(obj, command, runName)
        run = obj.acquire_run_until(command, runName, @(~) "");
        end

        function run = acquire_run_until(obj, command, runName, stopRule)
        command = core.ActuatorInput.cast_actuator_input_values( ...
            obj.Config.actuator, ...
            command);
        command = command(1);

        tcpClient = obj.open_mcu_tcp_client();
        pendingBytes = zeros(0, 1, "uint8");
        rawSamples = obj.empty_raw_samples();
        stopReason = "command_vector_complete";
        sentCommandCount = 0;
        lastProgressTimer = tic;

        try
            obj.write_request_header(tcpClient, obj.MaxSampleCount);
            initialCommandCount = min( ...
                obj.InitialCommandPrimeCount, ...
                obj.MaxSampleCount);
            obj.write_command_samples(tcpClient, command, initialCommandCount);
            sentCommandCount = initialCommandCount;
            obj.read_response_header(tcpClient, runName);

            while numel(rawSamples.TimestampUs) < obj.MaxSampleCount
                previousSampleCount = numel(rawSamples.TimestampUs);
                previousSentCommandCount = sentCommandCount;

                if sentCommandCount < obj.MaxSampleCount
                    nextCommandCount = min( ...
                        obj.CommandChunkSampleCount, ...
                        obj.MaxSampleCount - sentCommandCount);
                    obj.write_command_samples(tcpClient, command, nextCommandCount);
                    sentCommandCount = sentCommandCount + nextCommandCount;
                end

                availableByteCount = tcpClient.NumBytesAvailable;
                if availableByteCount > 0
                    readByteCount = min(availableByteCount, obj.ResultReadByteCount);
                    receivedBytes = read(tcpClient, readByteCount, "uint8");
                    pendingBytes = [pendingBytes; uint8(receivedBytes(:))];
                    [pendingBytes, newSamples] = obj.decode_pending_samples(pendingBytes);
                    rawSamples = obj.append_raw_samples(rawSamples, newSamples);
                end

                if numel(rawSamples.TimestampUs) > previousSampleCount
                    partialRun = obj.build_run(rawSamples, runName, "");
                    stopReason = string(stopRule(partialRun));
                    if strlength(stopReason) > 0
                        break
                    end
                end

                if sentCommandCount ~= previousSentCommandCount || ...
                        numel(rawSamples.TimestampUs) ~= previousSampleCount
                    lastProgressTimer = tic;
                elseif toc(lastProgressTimer) > obj.Config.mcu.timeoutSeconds
                    error("SelfBalancing:StreamingTimeout", ...
                        "Run '%s' made no streaming progress for %.2f s.", ...
                        runName, ...
                        obj.Config.mcu.timeoutSeconds);
                else
                    pause(0.001);
                end
            end

            clear tcpClient
        catch acquisitionError
            clear tcpClient
            rethrow(acquisitionError);
        end

        run = obj.build_run(rawSamples, runName, stopReason);
        end

        function stopReason = evaluate_loaded_stop(obj, run, zeroStats, tierCalibration)
        stopReason = "";

        if isempty(run.TimeSeconds)
            return
        end

        liftEncoderCounts = abs(obj.calculate_encoder_delta(run));
        maxLiftReached = liftEncoderCounts >= obj.MaxLiftEncoderCounts;

        sampleCount = numel(run.VelocityRadPerSec);
        if sampleCount >= tierCalibration.StartupSampleCount
            startupIndex = min(tierCalibration.StartupSampleCount, sampleCount);
            postStartupVelocity = run.VelocityRadPerSec(startupIndex:end);

            if max(abs(postStartupVelocity)) <= zeroStats.StoppedVelocityThreshold
                stopReason = "stall";
                return
            end
        end

        analysis = obj.analyze_terminal_steady_run(run);
        [loadEngaged, ~] = obj.evaluate_load_engagement( ...
            analysis, ...
            tierCalibration);
        baselineWindowElapsed = obj.loaded_decision_window_elapsed( ...
            sampleCount, ...
            tierCalibration);
        hasEvidence = analysis.SteadySampleCount >= ...
            obj.MinimumEvidenceSampleCount;
        hasMovingOutput = ~obj.is_stopped_velocity( ...
            analysis.SteadyVelocityMean, ...
            zeroStats);
        isUsableSteady = analysis.IsSteady && ...
            hasEvidence && ...
            analysis.SteadyVelocityStd <= tierCalibration.SteadyStdLimit && ...
            hasMovingOutput;

        if isUsableSteady
            if loadEngaged
                stopReason = "steady_state";
            else
                stopReason = "load_not_engaged";
            end
            return
        end

        if maxLiftReached
            stopReason = "max_lift_revolutions";
            return
        end

        if ~baselineWindowElapsed
            return
        end

        if ~loadEngaged
            stopReason = "load_not_engaged";
            return
        end

        if hasEvidence && hasMovingOutput
            stopReason = "load_engaged_unsteady";
        end
        end

        function stopReason = evaluate_reset_stop(obj, run, resetTargetCounts)
        stopReason = "";

        if isempty(run.EncoderCount)
            return
        end

        resetDeltaCounts = obj.calculate_encoder_delta(run);
        resetErrorCounts = resetDeltaCounts - resetTargetCounts;

        if abs(resetErrorCounts) <= obj.ResetToleranceEncoderCounts
            stopReason = "reset_complete";
            return
        end

        allowedOvershootCounts = abs(resetTargetCounts) + ...
            4 * obj.ResetToleranceEncoderCounts;
        if abs(resetDeltaCounts) > allowedOvershootCounts
            stopReason = "reset_overshoot";
        end
        end

        function zeroStats = analyze_zero_probe(obj, run)
        analysis = obj.analyze_terminal_steady_run(run);
        velocityMagnitude = abs(run.VelocityRadPerSec(:));
        stoppedVelocityThreshold = ...
            TorqueExperiment.calculate_percentile( ...
            velocityMagnitude, ...
            obj.StoppedVelocityPercentile);

        if stoppedVelocityThreshold <= 0
            stoppedVelocityThreshold = eps;
        end

        zeroStats = struct( ...
            "RunName", run.Name, ...
            "VelocityStd", std(run.VelocityRadPerSec(:), 0), ...
            "StoppedVelocityThreshold", stoppedVelocityThreshold, ...
            "Analysis", analysis);

        fprintf( ...
            "Learned stopped velocity threshold: %.2f rad/s\n", ...
            zeroStats.StoppedVelocityThreshold);
        end

        function analysis = analyze_terminal_steady_run(obj, run)
        analysis = obj.empty_analysis_row();
        sampleCount = numel(run.VelocityRadPerSec);

        if sampleCount < obj.MinimumEvidenceSampleCount
            return
        end

        latestValidStats = [];
        latestStartIndex = NaN;
        latestEndIndex = sampleCount;
        lastCandidateStart = sampleCount - obj.MinimumEvidenceSampleCount + 1;

        for startIndex = 1:lastCandidateStart
            indices = startIndex:sampleCount;
            stats = obj.calculate_segment_stats(run, indices);

            if obj.segment_is_flat(stats)
                latestValidStats = stats;
                latestStartIndex = startIndex;
                break
            end
        end

        if isempty(latestValidStats)
            indices = lastCandidateStart:sampleCount;
            latestValidStats = obj.calculate_segment_stats(run, indices);
            latestStartIndex = lastCandidateStart;
        else
            analysis.IsSteady = true;
        end

        analysis.SteadyStartIndex = latestStartIndex;
        analysis.SteadyEndIndex = latestEndIndex;
        analysis.SteadySampleCount = latestEndIndex - latestStartIndex + 1;
        analysis.SteadyVelocityMean = latestValidStats.VelocityMean;
        analysis.SteadyVelocityStd = latestValidStats.VelocityStd;
        analysis.SteadyVelocitySlope = latestValidStats.VelocitySlope;
        analysis.SteadyVelocitySlopeStdError = ...
            latestValidStats.VelocitySlopeStdError;
        end

        function stats = calculate_segment_stats(~, run, indices)
        timeSeconds = run.TimeSeconds(indices);
        velocity = run.VelocityRadPerSec(indices);
        timeSeconds = timeSeconds(:) - timeSeconds(1);
        velocity = velocity(:);

        coefficients = polyfit(timeSeconds, velocity, 1);
        fittedVelocity = polyval(coefficients, timeSeconds);
        residual = velocity - fittedVelocity;
        centeredTime = timeSeconds - mean(timeSeconds);
        timeEnergy = sum(centeredTime .^ 2);
        residualStd = std(residual, 0);

        if numel(velocity) > 2 && timeEnergy > 0
            slopeStdError = residualStd / sqrt(timeEnergy);
        else
            slopeStdError = Inf;
        end

        stats = struct( ...
            "VelocityMean", mean(velocity), ...
            "VelocityStd", residualStd, ...
            "VelocitySlope", coefficients(1), ...
            "VelocitySlopeStdError", slopeStdError);
        end

        function isFlat = segment_is_flat(obj, stats)
        if stats.VelocitySlope == 0 && stats.VelocitySlopeStdError == 0
            isFlat = true;
            return
        end

        if ~isfinite(stats.VelocitySlopeStdError)
            isFlat = false;
            return
        end

        slopeLimit = obj.TerminalFlatConfidence * ...
            max(stats.VelocitySlopeStdError, eps);
        isFlat = abs(stats.VelocitySlope) <= slopeLimit;
        end

        function tierCalibration = build_tier_calibration( ...
                obj, tier, repeatAnalyses, zeroStats)
        movingMask = false(numel(repeatAnalyses), 1);
        steadyStdValues = zeros(numel(repeatAnalyses), 1);
        settlingSampleCounts = zeros(numel(repeatAnalyses), 1);
        steadyVelocityMeans = zeros(numel(repeatAnalyses), 1);

        for analysisIndex = 1:numel(repeatAnalyses)
            analysis = repeatAnalyses(analysisIndex);
            steadyVelocityMeans(analysisIndex) = analysis.SteadyVelocityMean;
            movingMask(analysisIndex) = analysis.IsSteady && ...
                ~obj.is_stopped_velocity( ...
                analysis.SteadyVelocityMean, ...
                zeroStats);
            steadyStdValues(analysisIndex) = analysis.SteadyVelocityStd;
            settlingSampleCounts(analysisIndex) = max( ...
                0, ...
                analysis.SteadyStartIndex - 1);
        end

        if any(movingMask)
            steadyStdLimit = obj.SteadyStdMargin * ...
                max(steadyStdValues(movingMask));
            startupSampleCount = max( ...
                obj.MinimumEvidenceSampleCount, ...
                max(settlingSampleCounts(movingMask)) + ...
                obj.MinimumEvidenceSampleCount);
            noLoadVelocityMean = median(steadyVelocityMeans(movingMask));
            noLoadVelocityScatter = max([ ...
                std(steadyVelocityMeans(movingMask), 0), ...
                max(steadyStdValues(movingMask)), ...
                zeroStats.StoppedVelocityThreshold]);
            loadEngagementVelocityDeltaThreshold = ...
                obj.SteadyStdMargin * noLoadVelocityScatter;
            blocked = false;
        else
            steadyStdLimit = obj.SteadyStdMargin * zeroStats.VelocityStd;
            startupSampleCount = obj.MinimumEvidenceSampleCount;
            noLoadVelocityMean = NaN;
            noLoadVelocityScatter = NaN;
            loadEngagementVelocityDeltaThreshold = Inf;
            blocked = true;
        end

        blockedAtMassKg = NaN;
        if blocked
            blockedAtMassKg = 0;
        end

        steadyStdLimit = max( ...
            steadyStdLimit, ...
            zeroStats.StoppedVelocityThreshold);

        startupSampleCount = min(startupSampleCount, obj.MaxSampleCount);
        tierCalibration = struct( ...
            "SignedPwmPercent", tier.SignedPwmPercent, ...
            "Direction", tier.Direction, ...
            "PwmCommand", tier.PwmCommand, ...
            "NoLoadVelocityRadPerSec", noLoadVelocityMean, ...
            "NoLoadVelocityScatterRadPerSec", noLoadVelocityScatter, ...
            "LoadEngagementVelocityDeltaThresholdRadPerSec", ...
                loadEngagementVelocityDeltaThreshold, ...
            "SteadyStdLimit", steadyStdLimit, ...
            "StartupSampleCount", startupSampleCount, ...
            "Blocked", blocked, ...
            "BlockedAtMassKg", blockedAtMassKg);
        end

        function row = make_result_row( ...
                obj, stage, runName, massKg, tier, repeatIndex, run, ...
                analysis, stopReason, isStall)
        row = obj.result_row_template();
        row.Stage = string(stage);
        row.RunName = string(runName);
        row.MassKg = massKg;
        row.WheelRadiusM = obj.WheelRadiusM;
        row.Direction = tier.Direction;
        row.SignedPwmPercent = tier.SignedPwmPercent;
        row.PwmCommand = tier.PwmCommand;
        row.RepeatIndex = repeatIndex;
        row.RunDurationSeconds = obj.calculate_run_duration(run);
        row.StopReason = string(stopReason);
        row.IsSteady = analysis.IsSteady;
        row.IsStall = isStall;
        row.SteadyVelocityRadPerSec = analysis.SteadyVelocityMean;
        row.SteadyVelocityStdRadPerSec = analysis.SteadyVelocityStd;
        row.SteadyVelocitySlopeRadPerSec2 = analysis.SteadyVelocitySlope;
        row.LiftEncoderCounts = obj.calculate_encoder_delta(run);

        if stage == "loaded"
            row.TorqueNm = massKg * ...
                obj.GravityMetersPerSecondSquared * ...
                obj.WheelRadiusM;
        end
        end

        function row = add_load_engagement_metrics( ...
                obj, row, analysis, tierCalibration)
        [loadEngaged, velocityDelta] = obj.evaluate_load_engagement( ...
            analysis, ...
            tierCalibration);
        row.NoLoadVelocityRadPerSec = tierCalibration.NoLoadVelocityRadPerSec;
        row.NoLoadVelocityScatterRadPerSec = ...
            tierCalibration.NoLoadVelocityScatterRadPerSec;
        row.LoadEngagementVelocityDeltaThresholdRadPerSec = ...
            tierCalibration.LoadEngagementVelocityDeltaThresholdRadPerSec;
        row.LoadEngagementVelocityDeltaRadPerSec = velocityDelta;
        row.LoadEngaged = loadEngaged;
        end

        function [loadEngaged, velocityDelta] = ...
                evaluate_load_engagement(~, analysis, tierCalibration)
        velocityDelta = abs( ...
            analysis.SteadyVelocityMean - ...
            tierCalibration.NoLoadVelocityRadPerSec);
        loadEngaged = isfinite(velocityDelta) && ...
            velocityDelta >= ...
                tierCalibration.LoadEngagementVelocityDeltaThresholdRadPerSec;
        end

        function elapsed = loaded_decision_window_elapsed( ...
                obj, sampleCount, tierCalibration)
        decisionSampleCount = max( ...
            tierCalibration.StartupSampleCount, ...
            obj.MinimumEvidenceSampleCount);
        elapsed = sampleCount >= min(decisionSampleCount, obj.MaxSampleCount);
        end

        function print_run_summary(~, runName, row)
        if row.Stage == "loaded"
            fprintf( ...
                "  %-42s stop=%s steady=%d stall=%d velocity=%.6g rad/s baseline=%.6g delta=%.6g load_engaged=%d counts=%.0f\n", ...
                runName, ...
                row.StopReason, ...
                row.IsSteady, ...
                row.IsStall, ...
                row.SteadyVelocityRadPerSec, ...
                row.NoLoadVelocityRadPerSec, ...
                row.LoadEngagementVelocityDeltaRadPerSec, ...
                row.LoadEngaged, ...
                row.LiftEncoderCounts);
            return
        end

        fprintf( ...
            "  %-42s stop=%s steady=%d stall=%d velocity=%.6g rad/s counts=%.0f\n", ...
            runName, ...
            row.StopReason, ...
            row.IsSteady, ...
            row.IsStall, ...
            row.SteadyVelocityRadPerSec, ...
            row.LiftEncoderCounts);
        end

        function print_blocked_tier(~, tierCalibration, massKg)
        fprintf( ...
            "  Skipping %+.0f%% at %.9g kg; blocked after stall at %.9g kg.\n", ...
            tierCalibration.SignedPwmPercent, ...
            massKg, ...
            tierCalibration.BlockedAtMassKg);
        end

        function protocol = build_protocol(obj, actuatorCfg)
        protocol = core.Firmware.build_firmware_protocol_contract(actuatorCfg);
        if protocol.commandDataType ~= "int16"
            error("SelfBalancing:UnsupportedCommandType", ...
                "Self-balancing torque firmware currently expects int16 PWM commands.");
        end

        protocol.schemaId = obj.ProtocolSchemaId;
        protocol.sampleByteCount = obj.ProtocolSampleByteCount;
        end

        function massesKg = read_masses_kg(~, experimentSetup)
        if ~TorqueExperiment.struct_has_member(experimentSetup, "massesKg")
            error("SelfBalancing:MissingMasses", ...
                "Experiment setup must define massesKg.");
        end

        massesKg = experimentSetup.massesKg(:);
        if isempty(massesKg) || any(~isfinite(massesKg)) || any(massesKg < 0)
            error("SelfBalancing:InvalidMasses", ...
                "Experiment setup massesKg must contain finite nonnegative masses.");
        end

        end

        function wheelRadiusM = read_wheel_radius_m(~, experimentSetup)
        if ~TorqueExperiment.struct_has_member(experimentSetup, "wheelRadiusM")
            error("SelfBalancing:MissingWheelRadius", ...
                "Experiment setup must define wheelRadiusM.");
        end

        wheelRadiusM = experimentSetup.wheelRadiusM;
        if ~isscalar(wheelRadiusM) || ~isfinite(wheelRadiusM) || wheelRadiusM <= 0
            error("SelfBalancing:InvalidWheelRadius", ...
                "Experiment setup wheelRadiusM must be a positive finite scalar.");
        end
        end

        function countsPerRevolution = read_counts_per_revolution(~, cfg)
        if ~TorqueExperiment.struct_has_member(cfg, "output")
            error("SelfBalancing:MissingOutputConfig", ...
                "Config must define output.");
        end

        output = cfg.output;
        if ~TorqueExperiment.struct_has_member(output, "encoder")
            error("SelfBalancing:MissingEncoderConfig", ...
                "Config must define output.encoder.");
        end

        encoder = output.encoder;
        if ~TorqueExperiment.struct_has_member(encoder, "countsPerRevolution")
            error("SelfBalancing:MissingCountsPerRevolution", ...
                "Config must define output.encoder.countsPerRevolution.");
        end

        countsPerRevolution = encoder.countsPerRevolution;
        if ~isscalar(countsPerRevolution) || ...
                ~isfinite(countsPerRevolution) || ...
                countsPerRevolution <= 0
            error("SelfBalancing:InvalidCountsPerRevolution", ...
                "output.encoder.countsPerRevolution must be a positive finite scalar.");
        end
        end

        function tiers = build_signed_pwm_tiers(obj)
        tiers = repmat( ...
            struct( ...
            "SignedPwmPercent", 0, ...
            "Direction", 0, ...
            "PwmCommand", 0), ...
            numel(obj.PwmPercentages) * 2, ...
            1);
        tierIndex = 0;

        for pwmPercent = obj.PwmPercentages
            for direction = [1 -1]
                tierIndex = tierIndex + 1;
                pwmCommand = obj.pwm_command_from_percent(direction, pwmPercent);
                tiers(tierIndex).SignedPwmPercent = direction * pwmPercent;
                tiers(tierIndex).Direction = direction;
                tiers(tierIndex).PwmCommand = pwmCommand;
            end
        end
        end

        function tier = tier_from_calibration(~, tierCalibration)
        tier = struct( ...
            "SignedPwmPercent", tierCalibration.SignedPwmPercent, ...
            "Direction", tierCalibration.Direction, ...
            "PwmCommand", tierCalibration.PwmCommand);
        end

        function pwmCommand = pwm_command_from_percent(obj, direction, pwmPercent)
        if direction > 0
            rawCommand = obj.Config.actuator.upperLimit * pwmPercent / 100;
        else
            rawCommand = obj.Config.actuator.lowerLimit * pwmPercent / 100;
        end

        pwmCommand = core.ActuatorInput.cast_actuator_input_values( ...
            obj.Config.actuator, ...
            rawCommand);
        pwmCommand = pwmCommand(1);
        end

        function tcpClient = open_mcu_tcp_client(obj)
        endpoint = strtrim(string(obj.Config.mcu.host));
        try
            tcpClient = tcpclient( ...
                char(endpoint), ...
                obj.Config.mcu.port, ...
                "Timeout", ...
                obj.Config.mcu.timeoutSeconds);
        catch connectionError
            error("SelfBalancing:McuConnectionFailed", ...
                "Could not connect to MCU endpoint %s:%d. Last error: %s", ...
                endpoint, ...
                obj.Config.mcu.port, ...
                connectionError.message);
        end
        end

        function write_request_header(obj, tcpClient, commandSampleCount)
        obj.write_uint32_le(tcpClient, obj.RequestMagic);
        obj.write_uint16_le(tcpClient, obj.ProtocolVersion);
        obj.write_uint16_le(tcpClient, uint16(obj.Protocol.commandByteCount));
        obj.write_uint32_le(tcpClient, uint32(commandSampleCount));
        obj.write_uint32_le(tcpClient, obj.EndianMarker);
        obj.write_uint32_le(tcpClient, obj.Protocol.schemaId);
        end

        function read_response_header(obj, tcpClient, runName)
        headerBytes = obj.read_exact_bytes( ...
            tcpClient, ...
            obj.ResponseHeaderByteCount, ...
            runName, ...
            "response header");
        responseMagic = typecast(headerBytes(1:4), "uint32");
        protocolVersion = typecast(headerBytes(5:6), "uint16");
        sampleSizeBytes = typecast(headerBytes(7:8), "uint16");
        endianMarker = typecast(headerBytes(13:16), "uint32");
        schemaId = typecast(headerBytes(17:20), "uint32");

        if responseMagic ~= obj.ResponseMagic || ...
                protocolVersion ~= obj.ProtocolVersion || ...
                sampleSizeBytes ~= obj.Protocol.sampleByteCount || ...
                endianMarker ~= obj.EndianMarker || ...
                schemaId ~= obj.Protocol.schemaId
            error("SelfBalancing:BadResponseHeader", ...
                "Run '%s' response header does not match the self-balancing torque protocol.", ...
                runName);
        end
        end

        function write_command_samples(obj, tcpClient, command, commandCount)
        if commandCount <= 0
            return
        end

        commandSamples = repmat(command, commandCount, 1);
        commandSamples = obj.encode_command_samples(commandSamples);
        write(tcpClient, commandSamples(:), char(obj.Protocol.commandDataType));
        end

        function commandSamples = encode_command_samples(obj, commandSamples)
        switch string(obj.Protocol.commandDataType)
            case "int16"
                commandSamples = int16(commandSamples);
            otherwise
                error("SelfBalancing:UnsupportedCommandType", ...
                    "Unsupported command data type: %s.", ...
                    obj.Protocol.commandDataType);
        end
        end

        function [pendingBytes, samples] = decode_pending_samples(obj, pendingBytes)
        fullSampleCount = floor(numel(pendingBytes) / obj.Protocol.sampleByteCount);
        samples = obj.empty_raw_samples();

        if fullSampleCount == 0
            return
        end

        decodedByteCount = fullSampleCount * obj.Protocol.sampleByteCount;
        decodedBytes = pendingBytes(1:decodedByteCount);
        pendingBytes = pendingBytes((decodedByteCount + 1):end);
        sampleBytes = reshape( ...
            uint8(decodedBytes(:)), ...
            obj.Protocol.sampleByteCount, ...
            fullSampleCount);

        samples.TimestampUs = typecast( ...
            reshape(sampleBytes(1:4, :), [], 1), ...
            "uint32");
        samples.TimestampUs = samples.TimestampUs(:);
        samples.Command = typecast( ...
            reshape(sampleBytes(5:6, :), [], 1), ...
            "int16");
        samples.Command = double(samples.Command(:));
        samples.VelocityRadPerSec = typecast( ...
            reshape(sampleBytes(7:10, :), [], 1), ...
            "single");
        samples.VelocityRadPerSec = double(samples.VelocityRadPerSec(:));
        samples.EncoderCount = typecast( ...
            reshape(sampleBytes(11:18, :), [], 1), ...
            "int64");
        samples.EncoderCount = double(samples.EncoderCount(:));
        end

        function bytes = read_exact_bytes(obj, tcpClient, byteCount, runName, payloadName)
        bytes = zeros(byteCount, 1, "uint8");
        readCount = 0;
        lastProgressTimer = tic;

        while readCount < byteCount
            availableByteCount = tcpClient.NumBytesAvailable;

            if availableByteCount <= 0
                if toc(lastProgressTimer) > obj.Config.mcu.timeoutSeconds
                    error("SelfBalancing:TcpReadTimeout", ...
                        "Run '%s' received %.0f/%.0f bytes for %s before timeout.", ...
                        runName, ...
                        readCount, ...
                        byteCount, ...
                        payloadName);
                end

                pause(0.001);
                continue
            end

            readByteCount = min(availableByteCount, byteCount - readCount);
            receivedBytes = read(tcpClient, readByteCount, "uint8");
            nextReadCount = readCount + numel(receivedBytes);
            bytes((readCount + 1):nextReadCount) = uint8(receivedBytes(:));
            readCount = nextReadCount;
            lastProgressTimer = tic;
        end
        end

        function run = build_run(~, rawSamples, runName, stopReason)
        run = struct();
        run.Name = string(runName);
        run.StopReason = string(stopReason);
        run.TimestampUs = rawSamples.TimestampUs(:);
        run.Command = rawSamples.Command(:);
        run.VelocityRadPerSec = rawSamples.VelocityRadPerSec(:);
        run.EncoderCount = rawSamples.EncoderCount(:);

        if isempty(run.TimestampUs)
            run.TimeSeconds = zeros(0, 1);
            return
        end

        run.TimeSeconds = ...
            double(run.TimestampUs - run.TimestampUs(1)) / 1000000;
        run.TimeSeconds = run.TimeSeconds(:);
        end

        function rawSamples = append_raw_samples(~, rawSamples, newSamples)
        rawSamples.TimestampUs = [rawSamples.TimestampUs; newSamples.TimestampUs];
        rawSamples.Command = [rawSamples.Command; newSamples.Command];
        rawSamples.VelocityRadPerSec = [ ...
            rawSamples.VelocityRadPerSec; ...
            newSamples.VelocityRadPerSec];
        rawSamples.EncoderCount = [ ...
            rawSamples.EncoderCount; ...
            newSamples.EncoderCount];
        end

        function outputFolder = prepare_output_folder(obj)
        outputFolder = fullfile( ...
            fileparts(fileparts(obj.PlantRoot)), ...
            "resources", ...
            "self_balancing");
        if ~isfolder(outputFolder)
            mkdir(outputFolder);
        end
        outputFolder = string(outputFolder);
        end

        function outputPaths = write_outputs( ...
                ~, outputFolder, torqueResults, resetResults, rawRuns, calibration)
        timestamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
        matPath = fullfile(outputFolder, ...
            "self_balancing_torque_experiment_" + timestamp + ".mat");
        csvPath = fullfile(outputFolder, ...
            "self_balancing_torque_experiment_" + timestamp + ".csv");
        resetCsvPath = fullfile(outputFolder, ...
            "self_balancing_torque_resets_" + timestamp + ".csv");
        outputPaths = struct( ...
            "Timestamp", timestamp, ...
            "OutputFolder", outputFolder, ...
            "BaselineCachePath", string(fullfile( ...
                outputFolder, ...
                "self_balancing_torque_baseline.mat")), ...
            "MatPath", string(matPath), ...
            "TorqueResultsCsvPath", string(csvPath), ...
            "ResetResultsCsvPath", string(resetCsvPath));

        save( ...
            matPath, ...
            "torqueResults", ...
            "resetResults", ...
            "rawRuns", ...
            "calibration", ...
            "outputPaths");
        writetable(torqueResults, csvPath);
        writetable(resetResults, resetCsvPath);

        fprintf("\nSaved torque results: %s\n", csvPath);
        fprintf("Saved MATLAB result bundle: %s\n", matPath);
        end

        function sampleCount = calculate_minimum_evidence_sample_count(obj)
        sampleCount = max(12, ceil(sqrt(obj.Config.mcu.sampleRateHz)));
        end

        function durationSeconds = calculate_run_duration(~, run)
        if isempty(run.TimeSeconds)
            durationSeconds = 0;
            return
        end

        durationSeconds = run.TimeSeconds(end) - run.TimeSeconds(1);
        end

        function encoderDelta = calculate_encoder_delta(~, run)
        if isempty(run.EncoderCount)
            encoderDelta = 0;
            return
        end

        encoderDelta = run.EncoderCount(end) - run.EncoderCount(1);
        end

        function tf = is_stopped_velocity(~, velocityRadPerSec, zeroStats)
        tf = abs(velocityRadPerSec) <= zeroStats.StoppedVelocityThreshold;
        end

        function tableValue = rows_to_table(~, rows)
        if isempty(rows)
            tableValue = table();
            return
        end

        tableValue = struct2table(rows);
        end

        function entry = make_raw_run_log_entry(~, stage, runName, run)
        entry = struct( ...
            "Stage", string(stage), ...
            "RunName", string(runName), ...
            "Run", run);
        end
    end

    methods (Static, Access = private)
        function write_uint32_le(tcpClient, value)
        bytes = typecast(uint32(value), "uint8");
        write(tcpClient, bytes, "uint8");
        end

        function write_uint16_le(tcpClient, value)
        bytes = typecast(uint16(value), "uint8");
        write(tcpClient, bytes, "uint8");
        end

        function rawSamples = empty_raw_samples()
        rawSamples = struct( ...
            "TimestampUs", zeros(0, 1, "uint32"), ...
            "Command", zeros(0, 1), ...
            "VelocityRadPerSec", zeros(0, 1), ...
            "EncoderCount", zeros(0, 1));
        end

        function rows = empty_result_rows()
        rows = repmat( ...
            TorqueExperiment.result_row_template(), ...
            0, ...
            1);
        end

        function rawRuns = empty_raw_run_log()
        rawRuns = repmat( ...
            struct( ...
            "Stage", "", ...
            "RunName", "", ...
            "Run", struct()), ...
            0, ...
            1);
        end

        function row = result_row_template()
        row = struct( ...
            "Stage", "", ...
            "RunName", "", ...
            "MassKg", NaN, ...
            "WheelRadiusM", NaN, ...
            "Direction", NaN, ...
            "SignedPwmPercent", NaN, ...
            "PwmCommand", NaN, ...
            "RepeatIndex", NaN, ...
            "RunDurationSeconds", NaN, ...
            "StopReason", "", ...
            "IsSteady", false, ...
            "IsStall", false, ...
            "SteadyVelocityRadPerSec", NaN, ...
            "SteadyVelocityStdRadPerSec", NaN, ...
            "SteadyVelocitySlopeRadPerSec2", NaN, ...
            "LiftEncoderCounts", NaN, ...
            "NoLoadVelocityRadPerSec", NaN, ...
            "NoLoadVelocityScatterRadPerSec", NaN, ...
            "LoadEngagementVelocityDeltaThresholdRadPerSec", NaN, ...
            "LoadEngagementVelocityDeltaRadPerSec", NaN, ...
            "LoadEngaged", false, ...
            "TorqueNm", NaN);
        end

        function analysisRows = empty_analysis_rows()
        analysisRows = repmat( ...
            TorqueExperiment.empty_analysis_row(), ...
            0, ...
            1);
        end

        function analysis = empty_analysis_row()
        analysis = struct( ...
            "IsSteady", false, ...
            "SteadyStartIndex", NaN, ...
            "SteadyEndIndex", NaN, ...
            "SteadySampleCount", 0, ...
            "SteadyVelocityMean", NaN, ...
            "SteadyVelocityStd", NaN, ...
            "SteadyVelocitySlope", NaN, ...
            "SteadyVelocitySlopeStdError", NaN);
        end

        function tierCalibration = empty_tier_calibration(tierCount)
        tierCalibration = repmat( ...
            struct( ...
            "SignedPwmPercent", NaN, ...
            "Direction", NaN, ...
            "PwmCommand", NaN, ...
            "NoLoadVelocityRadPerSec", NaN, ...
            "NoLoadVelocityScatterRadPerSec", NaN, ...
            "LoadEngagementVelocityDeltaThresholdRadPerSec", NaN, ...
            "SteadyStdLimit", NaN, ...
            "StartupSampleCount", NaN, ...
            "Blocked", false, ...
            "BlockedAtMassKg", NaN), ...
            tierCount, ...
            1);
        end

        function percentileValue = calculate_percentile(values, percentile)
        values = sort(values(isfinite(values)));

        if isempty(values)
            percentileValue = NaN;
            return
        end

        position = 1 + (numel(values) - 1) * percentile / 100;
        lowerIndex = floor(position);
        upperIndex = ceil(position);

        if lowerIndex == upperIndex
            percentileValue = values(lowerIndex);
            return
        end

        fraction = position - lowerIndex;
        percentileValue = values(lowerIndex) + ...
            fraction * (values(upperIndex) - values(lowerIndex));
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end
    end
end
