classdef PidControllerCodeGenerator
    properties (Constant, Access = private)
        ModelName = "pid_controller_codegen_step"
        GeneratedControllerFolderName = "generated_pid_controller"
        TemporaryBuildFolderName = "sys_id_simulink_pid_codegen"
        AntiWindupMode = "clamping"
        DefaultFilterCoefficient = single(100)
    end

    methods
        function controllerData = prepare_controller_data(obj, cfg, controller)
        controllerData = obj.make_pid_controller_block_data( ...
            controller.PidController, ...
            cfg);
        end

        function result = run(obj, cfg, controllerData)
        codegenPath = obj.build_pid_controller_codegen_path( ...
            cfg.closedLoopMCUProject.path);

        fprintf("Controller codegen: running Simulink Coder PID Controller block...\n");
        obj.run_simulink_pid_controller_codegen(controllerData, codegenPath);

        fprintf("Generated Simulink PID controller C sources in:\n");
        fprintf("  %s\n", char(codegenPath));

        result = struct( ...
            "Path", codegenPath, ...
            "Data", controllerData);
        end
    end

    methods (Access = private)
        function codegenPath = build_pid_controller_codegen_path(obj, closedLoopMcuProjectPath)
        if exist(char(closedLoopMcuProjectPath), "dir") ~= 7
            error("ControllerCodegen:MissingClosedLoopProject", ...
                "Closed-loop project path does not exist: %s", ...
                char(closedLoopMcuProjectPath));
        end

        codegenPath = fullfile( ...
            closedLoopMcuProjectPath, ...
            "src", ...
            obj.GeneratedControllerFolderName);
        end

        function controllerData = make_pid_controller_block_data(obj, pidController, cfg)
        sampleRateHz = cfg.mcu.sampleRateHz;
        sampleTimeSeconds = 1 / sampleRateHz;
        discreteController = obj.make_discrete_controller(pidController, sampleTimeSeconds);
        filterCoefficient = obj.calculate_filter_coefficient(discreteController);

        controllerData = struct( ...
            "modelName", obj.ModelName, ...
            "proportionalGain", single(discreteController.Kp), ...
            "integralGain", single(discreteController.Ki), ...
            "derivativeGain", single(discreteController.Kd), ...
            "filterCoefficient", single(filterCoefficient), ...
            "sampleTimeSeconds", single(sampleTimeSeconds), ...
            "integratorMethod", obj.pid_formula_to_block_method(discreteController.IFormula), ...
            "filterMethod", obj.pid_formula_to_block_method(discreteController.DFormula), ...
            "antiWindupMode", obj.AntiWindupMode, ...
            "discreteController", obj.quantize_controller( ...
                discreteController, ...
                filterCoefficient));
        end

        function implementedController = quantize_controller(~, ...
                discreteController, filterCoefficient)
        implementedController = discreteController;
        implementedController.Kp = double(single(discreteController.Kp));
        implementedController.Ki = double(single(discreteController.Ki));
        implementedController.Kd = double(single(discreteController.Kd));
        if implementedController.Kd ~= 0
            implementedController.Tf = 1 / double(single(filterCoefficient));
        end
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

        function filterCoefficient = calculate_filter_coefficient(obj, discreteController)
        if discreteController.Kd == 0 && discreteController.Tf == 0
            filterCoefficient = obj.DefaultFilterCoefficient;
            return
        end

        if discreteController.Tf <= 0 || ~isfinite(discreteController.Tf)
            error("ControllerCodegen:InvalidDerivativeFilter", ...
                "PIDF derivative filter time constant must be finite and positive.");
        end

        filterCoefficient = 1 / discreteController.Tf;
        end

        function blockMethod = pid_formula_to_block_method(~, pidFormula)
        switch string(pidFormula)
            case "ForwardEuler"
                blockMethod = "Forward Euler";
            case "BackwardEuler"
                blockMethod = "Backward Euler";
            case "Trapezoidal"
                blockMethod = "Trapezoidal";
            otherwise
                error("ControllerCodegen:UnsupportedDiscreteFormula", ...
                    "Unsupported PID discrete formula: %s.", string(pidFormula));
        end
        end

        function run_simulink_pid_controller_codegen(obj, controllerData, codegenPath)
        obj.require_simulink_codegen_products();

        temporaryBuildRoot = fullfile(tempdir, obj.TemporaryBuildFolderName);
        modelFolder = fullfile(temporaryBuildRoot, "model");
        generatedWorkingRoot = fullfile(temporaryBuildRoot, "generated");
        cacheFolder = fullfile(temporaryBuildRoot, "cache");
        previousFileGenConfig = Simulink.fileGenControl("getConfig");
        cleanup = onCleanup(@() obj.restore_simulink_codegen_environment( ...
            previousFileGenConfig, controllerData.modelName));

        obj.prepare_empty_folder(temporaryBuildRoot);
        mkdir(char(modelFolder));
        mkdir(char(generatedWorkingRoot));
        mkdir(char(cacheFolder));

        Simulink.fileGenControl( ...
            "set", ...
            "CacheFolder", char(cacheFolder), ...
            "CodeGenFolder", char(generatedWorkingRoot), ...
            "CodeGenFolderStructure", ...
            Simulink.filegen.CodeGenFolderStructure.ModelSpecific, ...
            "createDir", true);

        obj.build_simulink_pid_model(controllerData, modelFolder);
        slbuild( ...
            char(controllerData.modelName), ...
            "StandaloneCoderTarget", ...
            "GenerateCodeOnly", true, ...
            "ForceTopModelBuild", true);

        buildFolders = RTW.getBuildDir(char(controllerData.modelName));
        obj.copy_generated_sources(buildFolders, codegenPath);
        obj.write_firmware_adapter(codegenPath, controllerData.modelName);
        end

        function require_simulink_codegen_products(~)
        if license("test", "Simulink") ~= 1
            error("ControllerCodegen:MissingSimulink", ...
                "Simulink is required to generate the PID Controller block code.");
        end

        if license("test", "Real-Time_Workshop") ~= 1
            error("ControllerCodegen:MissingSimulinkCoder", ...
                "Simulink Coder is required to generate PID controller C sources.");
        end
        end

        function restore_simulink_codegen_environment(~, previousFileGenConfig, modelName)
        if bdIsLoaded(char(modelName))
            close_system(char(modelName), 0);
        end

        Simulink.fileGenControl("setConfig", "config", previousFileGenConfig);
        end

        function prepare_empty_folder(~, folderPath)
        if exist(char(folderPath), "dir") == 7
            rmdir(char(folderPath), "s");
        end

        mkdir(char(folderPath));
        end

        function build_simulink_pid_model(obj, controllerData, modelFolder)
        modelName = controllerData.modelName;

        if bdIsLoaded(char(modelName))
            close_system(char(modelName), 0);
        end

        new_system(char(modelName));
        obj.configure_model(modelName, controllerData);
        obj.add_controller_blocks(modelName, controllerData);
        save_system(char(modelName), char(fullfile(modelFolder, modelName + ".slx")));
        end

        function configure_model(~, modelName, controllerData)
        sampleTimeText = num2str(controllerData.sampleTimeSeconds, "%.9g");

        set_param( ...
            char(modelName), ...
            "SolverType", "Fixed-step", ...
            "Solver", "FixedStepDiscrete", ...
            "FixedStep", sampleTimeText, ...
            "StopTime", sampleTimeText, ...
            "MatFileLogging", "off", ...
            "SystemTargetFile", "grt.tlc", ...
            "TargetLang", "C", ...
            "GenCodeOnly", "on", ...
            "GenerateMakefile", "off", ...
            "GenerateReport", "off", ...
            "RTWVerbose", "off", ...
            "CodeInterfacePackaging", "Nonreusable function", ...
            "ParamSuppressDoubleToSinglePrecisionLossMsg", "on", ...
            "ProdHWDeviceType", "Generic->32-bit Embedded Processor", ...
            "TargetHWDeviceType", "Generic->32-bit Embedded Processor");
        end

        function add_controller_blocks(obj, modelName, controllerData)
        obj.add_inport(modelName, "reference", 1, [30 55 70 75]);
        obj.add_inport(modelName, "velocity", 2, [30 115 70 135]);
        obj.add_inport(modelName, "outMin", 3, [190 205 230 225]);
        obj.add_inport(modelName, "outMax", 4, [190 165 230 185]);
        errorPath = obj.block_path(modelName, "error");
        pidPath = obj.block_path(modelName, "pid");
        commandPath = obj.block_path(modelName, "command");

        add_block( ...
            "simulink/Math Operations/Sum", ...
            char(errorPath), ...
            "Inputs", "+-", ...
            "IconShape", "rectangular", ...
            "Position", [125 75 160 115]);

        add_block( ...
            "simulink/Discrete/Discrete PID Controller", ...
            char(pidPath), ...
            "Position", [245 75 390 145]);
        obj.configure_pid_block(pidPath, controllerData);

        add_block( ...
            "simulink/Ports & Subsystems/Out1", ...
            char(commandPath), ...
            "Port", "1", ...
            "OutDataTypeStr", "single", ...
            "Position", [450 95 490 115]);

        add_line(char(modelName), "reference/1", "error/1", "autorouting", "on");
        add_line(char(modelName), "velocity/1", "error/2", "autorouting", "on");
        add_line(char(modelName), "error/1", "pid/1", "autorouting", "on");
        add_line(char(modelName), "outMax/1", "pid/2", "autorouting", "on");
        add_line(char(modelName), "outMin/1", "pid/3", "autorouting", "on");
        add_line(char(modelName), "pid/1", "command/1", "autorouting", "on");
        end

        function inportPath = add_inport(obj, modelName, name, portNumber, position)
        inportPath = obj.block_path(modelName, name);

        add_block( ...
            "simulink/Ports & Subsystems/In1", ...
            char(inportPath), ...
            "Port", num2str(portNumber), ...
            "OutDataTypeStr", "single", ...
            "Position", position);
        end

        function blockPath = block_path(~, modelName, blockName)
        blockPath = modelName + "/" + blockName;
        end

        function configure_pid_block(~, pidPath, controllerData)
        sampleTimeText = num2str(controllerData.sampleTimeSeconds, "%.9g");

        set_param( ...
            char(pidPath), ...
            "Controller", "PID", ...
            "Form", "Parallel", ...
            "TimeDomain", "Discrete-time", ...
            "ControllerParametersSource", "internal", ...
            "P", num2str(controllerData.proportionalGain, "%.9g"), ...
            "I", num2str(controllerData.integralGain, "%.9g"), ...
            "D", num2str(controllerData.derivativeGain, "%.9g"), ...
            "UseFilter", "on", ...
            "N", num2str(controllerData.filterCoefficient, "%.9g"), ...
            "UseKiTs", "off", ...
            "IntegratorMethod", controllerData.integratorMethod, ...
            "FilterMethod", controllerData.filterMethod, ...
            "SampleTime", sampleTimeText, ...
            "LimitOutput", "on", ...
            "SatLimitsSource", "external", ...
            "AntiWindupMode", controllerData.antiWindupMode, ...
            "InitialConditionSource", "internal", ...
            "InitialConditionForIntegrator", "0", ...
            "InitialConditionForFilter", "0", ...
            "ExternalReset", "none");
        end

        function copy_generated_sources(obj, buildFolders, codegenPath)
        obj.prepare_empty_folder(codegenPath);

        sourceFolders = string(buildFolders.BuildDirectory);
        sharedUtilsFolder = fullfile( ...
            string(buildFolders.CodeGenFolder), ...
            string(buildFolders.SharedUtilsTgtDir));

        if exist(char(sharedUtilsFolder), "dir") == 7
            sourceFolders = [sourceFolders, sharedUtilsFolder];
        end

        for folderIndex = 1:numel(sourceFolders)
            obj.copy_c_family_files(sourceFolders(folderIndex), codegenPath);
        end

        obj.copy_matlab_support_headers(codegenPath);
        end

        function copy_c_family_files(obj, sourceFolder, destinationFolder)
        filePatterns = ["*.c", "*.h", "*.cpp", "*.hpp"];

        for patternIndex = 1:numel(filePatterns)
            files = dir(fullfile(sourceFolder, filePatterns(patternIndex)));

            for fileIndex = 1:numel(files)
                fileName = string(files(fileIndex).name);

                if obj.is_generated_main_file(fileName)
                    continue
                end

                copyfile( ...
                    fullfile(files(fileIndex).folder, files(fileIndex).name), ...
                    char(destinationFolder));
            end
        end
        end

        function tf = is_generated_main_file(~, fileName)
        tf = fileName == "main.c" || ...
            fileName == "main.cpp" || ...
            endsWith(fileName, "_main.c") || ...
            endsWith(fileName, "_main.cpp");
        end

        function copy_matlab_support_headers(~, codegenPath)
        supportHeaderPaths = [
            fullfile(matlabroot, "extern", "include", "tmwtypes.h")
            fullfile(matlabroot, "simulink", "include", "rtw_continuous.h")
            fullfile(matlabroot, "simulink", "include", "rtw_solver.h")
            ];

        for headerIndex = 1:numel(supportHeaderPaths)
            headerPath = supportHeaderPaths(headerIndex);

            if exist(char(headerPath), "file") ~= 2
                error("ControllerCodegen:MissingSupportHeader", ...
                    "Simulink support header not found: %s.", ...
                    char(headerPath));
            end

            copyfile(char(headerPath), char(codegenPath));
        end
        end

        function write_firmware_adapter(obj, codegenPath, modelName)
        obj.write_text_file( ...
            fullfile(codegenPath, "pid_controller_generated_api.h"), ...
            obj.firmware_adapter_header_lines());
        obj.write_text_file( ...
            fullfile(codegenPath, "pid_controller_generated_api.c"), ...
            obj.firmware_adapter_source_lines(modelName));
        end

        function write_text_file(~, filePath, lines)
        fileId = fopen(char(filePath), "w");

        if fileId < 0
            error("ControllerCodegen:CannotWriteAdapter", ...
                "Could not write generated firmware adapter: %s.", ...
                char(filePath));
        end

        cleanup = onCleanup(@() fclose(fileId));

        for lineIndex = 1:numel(lines)
            fprintf(fileId, "%s\n", char(lines(lineIndex)));
        end
        end

        function lines = firmware_adapter_header_lines(~)
        lines = [
            "#pragma once"
            ""
            "#ifdef __cplusplus"
            "extern ""C"" {"
            "#endif"
            ""
            "void pid_controller_generated_reset(void);"
            "float pid_controller_generated_update("
            "  float reference,"
            "  float velocity,"
            "  float outMin,"
            "  float outMax);"
            ""
            "#ifdef __cplusplus"
            "}"
            "#endif"
            ];
        end

        function lines = firmware_adapter_source_lines(~, modelName)
        lines = [
            "#include ""pid_controller_generated_api.h"""
            "#include """ + modelName + ".h"""
            ""
            "void pid_controller_generated_reset(void)"
            "{"
            "  " + modelName + "_initialize();"
            "}"
            ""
            "float pid_controller_generated_update("
            "  float reference,"
            "  float velocity,"
            "  float outMin,"
            "  float outMax)"
            "{"
            "  " + modelName + "_U.reference = reference;"
            "  " + modelName + "_U.velocity = velocity;"
            "  " + modelName + "_U.outMin = outMin;"
            "  " + modelName + "_U.outMax = outMax;"
            ""
            "  " + modelName + "_step();"
            ""
            "  return " + modelName + "_Y.command;"
            "}"
            ];
        end
    end
end
