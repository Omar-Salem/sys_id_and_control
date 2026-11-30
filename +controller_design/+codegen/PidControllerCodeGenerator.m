classdef PidControllerCodeGenerator
    properties (Constant, Access = private)
        ModelName = "pid_controller_codegen_step"
        GeneratedControllerFolderName = "generated_controller"
    end

    methods
        function controllerData = prepare_controller_data(obj, cfg, controller)
        implementation = controller_design.codegen.PidControllerImplementation();
        controllerData = implementation.prepare( ...
            controller.PidController, cfg, obj.ModelName);
        end

        function result = run(obj, cfg, controllerData, verify)
        codegenPath = obj.build_codegen_path(cfg.closedLoopMCUProject.path);
        fprintf("Controller codegen: running Simulink Coder PID Controller block...\n");

        builder = controller_design.codegen.SimulinkPidBuilder();
        limits=[signals.ActuatorInput.lower_limit(cfg.actuators), ...
            signals.ActuatorInput.upper_limit(cfg.actuators)];
        verification=builder.run(controllerData,codegenPath,limits, ...
            cfg.controller.generatedCodeVerification,verify);

        fprintf("Generated Simulink PID controller C sources in:\n");
        fprintf("  %s\n", char(codegenPath));
        result = struct( ...
            "Path", codegenPath, ...
            "Data", controllerData,"Verification",verification);
        end
    end

    methods (Access = private)
        function codegenPath = build_codegen_path(obj, closedLoopMcuProjectPath)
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
    end
end
