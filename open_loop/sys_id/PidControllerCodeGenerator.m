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

        maximumCoefficientCount = 3;
        if numel(num_normalized) > maximumCoefficientCount || ...
                numel(den_normalized) > maximumCoefficientCount
            error("ControllerCodegen:UnsupportedControllerOrder", ...
                "Generated PID controller supports at most second-order transfer functions.");
        end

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
            single(0), ...           % velocity
            coder.Constant(controllerData.numerator), ...
            coder.Constant(controllerData.denominator), ...
            single(0), ...           % outMin runtime scalar
            single(0) ...            % outMax runtime scalar
            }, ...
            "-d", ...
            char(codegenPath));


        obj.remove_codegen_host_interface_artifacts(codegenPath);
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
