classdef DcMotorVelocityDeadzonePolicy < DeadzonePolicy
    methods
        function seconds = recovery_seconds(~, dynamics)
        seconds = dynamics.InputDelay + 4*dynamics.Tau;
        end

        function tolerance = motion_tolerance(~,cfg,measured,expected)
        settings=cfg.controller.generatedCodeVerification;
        tolerance=settings.absoluteToleranceOutputSpanFraction*range(double(measured))+ ...
            settings.relativeTolerance*max(abs(double(expected)));
        end

        function parameters = friction_parameters(~,cfg,result)
        summary = result.Summary;
        parameters = single([summary.ForwardBreakawayCommand,summary.ForwardHoldCommand, ...
            summary.ReverseBreakawayCommand,summary.ReverseHoldCommand, ...
            summary.MinimumMeaningfulForwardOutput,summary.MinimumMeaningfulReverseOutput, ...
            summary.StoppedOutputThreshold,2*pi/cfg.outputs(1).encoder.countsPerRevolution]);
        end

        function verifier = controller_verifier(obj,cfg,deadzone,identification)
        verifier = DcMotorControllerVerifier(obj,cfg,deadzone,identification);
        end

        function protocol = condition_protocol(obj,cfg,protocol,result)
        parameters = obj.friction_parameters(cfg,result);
        protocol.InputCalibration = [typecast(uint32(result.Timing.MeasureSampleCount),'uint8').'; ...
            reshape(typecast(parameters,'uint8'),[],1)];
        end

        function export_parameters(~,cfg,result)
        DcMotorVelocityDeadzonePolicy.write_deadzone_parameters(cfg,result);
        end

        function position = position_control(~)
        position = false;
        end

        function report = verify_implementation(obj,cfg,result)
        % Replay actual discovery measurements/commands through the firmware
        % kernel. The observed endpoint is an offline target, not new sensor data.
        root = fileparts(which('setup_sys_id_paths'));
        source = fullfile(fileparts(mfilename('fullpath')),'MotorFrictionReplay.cpp');
        include = fullfile(root,'firmware','plants','dc_motor_velocity','dc_motor_velocity_common','src');
        folder = tempname; mkdir(folder);
        cleanup = onCleanup(@() rmdir(folder,'s'));
        samples = result.Timing.MeasureSampleCount;
        name = 'motor_friction_replay';
        mex('-R2018a','-silent',['-I' include], ...
            sprintf('-DPOSITION_CONTROL=%d',obj.position_control()), ...
            sprintf('-DMOTION_WINDOW_SAMPLES=%d',samples),source,'-outdir',folder,'-output',name);
        addpath(folder);
        pathCleanup = onCleanup(@() rmpath(folder));
        parameters = obj.friction_parameters(cfg,result);
        finite = true; motionMatches = true; directionPreserved = true; noExtraEffortAtTarget = true;
        zeroEffortStops = true;
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        count = 0;
        captures = [result.RunSummaries;result.SearchSummaries];
        for index = 1:numel(captures)
            raw = captures{index}.RawRun;
            measured = single(signals.RunData.primary_output(raw));
            effort = single(raw.u);
            reference = repmat(measured(end),size(measured));
            [actual,motion,conditioned] = motor_friction_replay(measured,reference,effort,parameters,uint32(mod(raw.t,2^32)));
            expected = obj.motion_output(raw,samples);
            errorLimit = obj.motion_tolerance(cfg,measured,expected);
            motionMatches = motionMatches && all(abs(double(motion)-double(expected))<=errorLimit);
            finite = finite && all(isfinite([actual;conditioned])) && all([actual;conditioned]>=limits(1) & [actual;conditioned]<=limits(2));
            directionPreserved = directionPreserved && all(sign(actual)==sign(effort)) && all(sign(conditioned)==sign(effort));
            noExtraEffortAtTarget = noExtraEffortAtTarget && actual(end)==effort(end);
            zeroEffortStops = zeroEffortStops && all(conditioned(effort==0)==0);
            count = count+numel(measured);
        end
        clear motor_friction_replay
        clear pathCleanup
        report = struct('Passed',finite && motionMatches && directionPreserved && noExtraEffortAtTarget && zeroEffortStops, ...
            'FiniteAndBounded',finite,'FilteredMotionMatches',motionMatches, ...
            'EffortDirectionPreserved',directionPreserved,'NoExtraEffortAtTarget',noExtraEffortAtTarget, ...
            'ZeroEffortStops',zeroEffortStops, ...
            'RecordedSampleCount',count, ...
            'Interpretation',"Native firmware compensation kernel replay on recorded discovery signals; endpoint target is taken from each capture. This is not closed-loop hardware qualification.");
        assert(report.Passed,'MotorFriction:VerificationFailed', ...
            'Recorded-data firmware friction replay failed.');
        end

        function gain = response_gain(~, dynamics)
        gain = dynamics.Gain;
        end

        function output = motion_output(~, raw, ~)
        output = signals.RunData.primary_output(raw);
        end

        function cfg = measurement_config(~, cfg)
        end

        function profile = discovery_profile(obj, cfg)
        inputStepFraction = 0.01;
        forwardInputLevels = DcMotorVelocityDeadzonePolicy.build_input_levels( ...
            cfg.actuators, ...
            0, ...
            signals.ActuatorInput.upper_limit(cfg.actuators), ...
            inputStepFraction);
        reverseInputLevels = DcMotorVelocityDeadzonePolicy.build_input_levels( ...
            cfg.actuators, ...
            0, ...
            signals.ActuatorInput.lower_limit(cfg.actuators), ...
            inputStepFraction);
        sweeps = [
            struct("Name", "forward", "InputLevels", forwardInputLevels)
            struct("Name", "reverse", "InputLevels", reverseInputLevels)
            ];

        profile = struct( ...
            "Sweeps", sweeps, ...
            "CommandStepDescription", sprintf("%.2f%% of range", 100 * inputStepFraction), ...
            "RepeatCount", obj.RepeatCount, ...
            "ConfirmationCount", obj.ConfirmationCount, ...
            "RequireBreakawayAboveHold", true);
        end

        function handle_result(~, ~, result)
        if ~result.Summary.IsComplete
            error("Deadzone:IncompleteThresholdSet", ...
                "Motor deadzone parameters were not written because the threshold set is incomplete. Fix the deadzone/stiction run before continuing to identification and controller code generation.");
        end
        end
    end

    methods (Static, Access = private)
        function inputLevels = build_input_levels( ...
                actuatorCfg, startCommand, stopCommand, inputStepFraction)
        inputSpan = abs(stopCommand - startCommand);
        inputStep = sign(stopCommand - startCommand) * inputStepFraction * inputSpan;
        rawLevels = startCommand:inputStep:stopCommand;
        rawLevels = [rawLevels, stopCommand];
        inputLevels = unique( ...
            signals.ActuatorInput.cast_actuator_input_values(actuatorCfg, rawLevels), ...
            "stable");
        inputLevels = inputLevels(:);

        if numel(inputLevels) < 2
            error("Deadzone:InsufficientCommandLevels", ...
                "Deadzone discovery requires at least two command levels.");
        end
        end

        function write_deadzone_parameters(cfg, result)
        summary = result.Summary;
        deadzoneParametersPath = fullfile( ...
            string(cfg.closedLoopMCUProject.path), ...
            "..", ...
            string(cfg.mcu.plantIdentity)+"_deadzone_parameters.txt");
        fileId = fopen(deadzoneParametersPath, "w");

        if fileId < 0
            error("Deadzone:DeadzoneParametersFileOpenFailed", ...
                "Could not open deadzone/stiction parameters file: %s", ...
                deadzoneParametersPath);
        end

        cleanup = onCleanup(@() fclose(fileId));
        fprintf(fileId, "# Generated by measured motor deadzone/stiction discovery.\n\n");
        fprintf(fileId, "FORWARD_BREAKAWAY_PWM=%.9g\n", ...
            summary.ForwardBreakawayCommand);
        fprintf(fileId, "FORWARD_COULOMB_PWM=%.9g\n", ...
            summary.ForwardHoldCommand);
        fprintf(fileId, "REVERSE_BREAKAWAY_PWM=%.9g\n", ...
            summary.ReverseBreakawayCommand);
        fprintf(fileId, "REVERSE_COULOMB_PWM=%.9g\n", ...
            summary.ReverseHoldCommand);
        fprintf(fileId, ...
            "MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC=%.9g\n", ...
            summary.MinimumMeaningfulForwardOutput);
        fprintf(fileId, ...
            "MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC=%.9g\n", ...
            summary.MinimumMeaningfulReverseOutput);
        fprintf(fileId, ...
            "STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC=%.9g\n", ...
            summary.StoppedOutputThreshold);
        fprintf(fileId, "MOTION_WINDOW_SAMPLES=%d\n",result.Timing.MeasureSampleCount);
        clear cleanup
        fprintf("Wrote deadzone/stiction parameters: %s\n", deadzoneParametersPath);
        end
    end
end
