classdef PidControllerCodeGenerator
    methods
        function result = run(obj, cfg, controller)
        codegenPath = obj.build_pid_controller_codegen_path( ...
            cfg.closedLoopMCUProject.path);
        controllerData = obj.make_pid_controller_codegen_data( ...
            controller.PidController, ...
            cfg);

        fprintf("Controller codegen: running MATLAB Coder...\n");
        obj.run_matlab_pid_controller_codegen(controllerData, codegenPath);

        fprintf("Generated MATLAB Coder PID controller C sources in:\n");
        fprintf("  %s\n", char(codegenPath));

        result = struct( ...
            "Path", codegenPath, ...
            "Data", controllerData);
        end
    end

    methods (Access = private)
        function codegenPath = build_pid_controller_codegen_path(~, closedLoopMcuProjectPath)
        if exist(char(closedLoopMcuProjectPath), "dir") ~= 7
            error("ControllerCodegen:MissingClosedLoopProject", ...
                "Closed-loop project path does not exist: %s", ...
                char(closedLoopMcuProjectPath));
        end

        codegenPath = fullfile( ...
            closedLoopMcuProjectPath, ...
            "src", ...
            "generated_pid_controller");
        end

        function controllerData = make_pid_controller_codegen_data(obj, pidController, cfg)
        sampleRateHz = cfg.mcu.sampleRateHz;
        sampleTimeSeconds = 1 / sampleRateHz;
        discreteController = obj.make_discrete_controller(pidController, sampleTimeSeconds);
        discreteControllerTf = tf(discreteController);
        [numerator, denominator] = tfdata(discreteControllerTf, "v");

        % Extract coefficients
        numerator = numerator(:).';
        denominator = denominator(:).';
        normalization = denominator(1);

        if normalization == 0
            error("ControllerCodegen:InvalidDenominator", ...
                "Controller denominator leading term must be nonzero.");
        end

        % Normalize coefficients
        num_normalized = numerator ./ normalization;
        den_normalized = denominator ./ normalization;

        % Force arrays to be exactly 3 elements long (padded with zeros)
        padded_num = zeros(1, 3);
        padded_den = zeros(1, 3);

        padded_num(1:numel(num_normalized)) = num_normalized;
        padded_den(1:numel(den_normalized)) = den_normalized;

        % Assign to output struct
        controllerData = struct();
        controllerData.numerator = single(padded_num);
        controllerData.denominator = single(padded_den);
        controllerData.sampleTimeSeconds = single(sampleTimeSeconds);

        end

        function discreteController = make_discrete_controller(~, pidController, sampleTimeSeconds)
        controllerSampleTime = pidController.Ts;

        if controllerSampleTime == 0
            discreteController = c2d(pidController, sampleTimeSeconds, "tustin");
            return
        end

        if controllerSampleTime < 0
            error("ControllerCodegen:InvalidControllerSampleTime", ...
                "Controller sample time must be continuous, fixed discrete, or equal to the MCU sample time.");
        end

        sampleTimeTolerance = max(eps(sampleTimeSeconds), 1e-12);
        if abs(controllerSampleTime - sampleTimeSeconds) <= sampleTimeTolerance
            discreteController = pidController;
            return
        end

        discreteController = d2d(pidController, sampleTimeSeconds, "tustin");
        end

        function run_matlab_pid_controller_codegen(obj, controllerData, codegenPath)
        if exist(char(codegenPath), "dir") ~= 7
            mkdir(char(codegenPath));
        else
            rmdir(char(codegenPath), "s");
            mkdir(char(codegenPath));
        end

        entryPointFolder = obj.write_codegen_entry_point_source();
        previousPath = path;
        pathCleanup = onCleanup(@() path(previousPath));
        folderCleanup = onCleanup(@() obj.remove_codegen_work_folder(entryPointFolder));
        addpath(char(entryPointFolder));

        coderCfg = coder.config("lib");
        coderCfg.TargetLang = "C";
        coderCfg.GenCodeOnly = true;
        coderCfg.GenerateExampleMain = "DoNotGenerate";
        coderCfg.HardwareImplementation.ProdHWDeviceType = ...
            "Generic->32-bit Embedded Processor";
        coderCfg.HardwareImplementation.TargetHWDeviceType = ...
            "Generic->32-bit Embedded Processor";

        codegen( ...
            "-config", ...
            coderCfg, ...
            "pid_controller_codegen_step", ...
            "-args", ...
            { ...
            single(0), ...           % reference
            single(0), ...           % setpoint
            coder.Constant(controllerData.numerator), ...
            coder.Constant(controllerData.denominator), ...
            single(0), ...           % outMin runtime scalar
            single(0) ...            % outMax runtime scalar
            }, ...
            "-d", ...
            char(codegenPath));


        obj.remove_codegen_host_interface_artifacts(codegenPath);

        clear pathCleanup folderCleanup
        end

        function entryPointFolder = write_codegen_entry_point_source(~)
        entryPointFolder = string(tempname);
        mkdir(char(entryPointFolder));

        entryPointPath = fullfile(entryPointFolder, "pid_controller_codegen_step.m");
        fileId = fopen(char(entryPointPath), "w");
        if fileId < 0
            error("ControllerCodegen:EntryPointOpenFailed", ...
                "Could not create temporary MATLAB Coder entry point: %s", ...
                char(entryPointPath));
        end

        cleanup = onCleanup(@() fclose(fileId));
        sourceLines = [
            "function output = pid_controller_codegen_step( ..."
            "    reference, velocity, numerator, denominator, outMin, outMax)"
            "%#codegen"
            "errorSignal = reference - velocity;"
            ""
            "% Persistent states for 2nd-order Direct Form II Transposed structure"
            "persistent b_states"
            "if isempty(b_states)"
            "    b_states = zeros(2, 1, ""like"", errorSignal);"
            "end"
            ""
            "% Compute the raw, unconstrained control signal"
            "% numerator = [b0, b1, b2], denominator = [1, a1, a2]"
            "rawOutput = numerator(1) * errorSignal + b_states(1);"
            ""
            "% Apply hard saturation limits for the ESP32 actuator"
            "if rawOutput > outMax"
            "    output = outMax;"
            "elseif rawOutput < outMin"
            "    output = outMin;"
            "else"
            "    output = rawOutput;"
            "end"
            ""
            "% Clamping Anti-Windup: Only update states if not saturated,"
            "% or if the error helps move the output away from the saturation limit."
            "isSaturated = (rawOutput ~= output);"
            "sameSign = sign(errorSignal) == sign(rawOutput);"
            ""
            "if ~(isSaturated && sameSign)"
            "    % Update internal filter states"
            "    b_states(1) = numerator(2) * errorSignal - denominator(2) * output + b_states(2);"
            "    b_states(2) = numerator(3) * errorSignal - denominator(3) * output;"
            "end"
            "end"
            ];


        for lineIndex = 1:numel(sourceLines)
            fprintf(fileId, "%s\n", char(sourceLines(lineIndex)));
        end

        clear cleanup
        end


        function remove_codegen_work_folder(~, workFolder)
        if exist(char(workFolder), "dir") == 7
            rmdir(char(workFolder), "s");
        end
        end

        function remove_codegen_host_interface_artifacts(~, codegenPath)
        hostArtifactPaths = [
            fullfile(codegenPath, "examples")
            fullfile(codegenPath, "interface")
            ];

        for artifactIndex = 1:numel(hostArtifactPaths)
            artifactPath = hostArtifactPaths(artifactIndex);
            if exist(char(artifactPath), "dir") == 7
                rmdir(char(artifactPath), "s");
            end
        end
        end
    end
end
