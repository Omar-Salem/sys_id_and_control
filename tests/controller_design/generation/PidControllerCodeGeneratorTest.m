classdef PidControllerCodeGeneratorTest < matlab.unittest.TestCase
    methods (Test)
        function preparesSinglePrecisionImplementationAtMcuRate(testCase)
        cfg = struct("mcu", struct("sampleRateHz", 200));
        controller = struct("PidController", pid(2, 3, 0.5, 0.02));
        generator = controller_design.codegen.PidControllerCodeGenerator();

        data = generator.prepare_controller_data(cfg, controller);

        testCase.verifyEqual(data.modelName, "pid_controller_codegen_step");
        testCase.verifyClass(data.proportionalGain, "single");
        testCase.verifyClass(data.integralGain, "single");
        testCase.verifyClass(data.derivativeGain, "single");
        testCase.verifyClass(data.filterCoefficient, "single");
        testCase.verifyClass(data.sampleTimeSeconds, "single");
        testCase.verifyEqual(data.sampleTimeSeconds, single(1 / 200));
        testCase.verifyEqual(data.antiWindupMode, "clamping");
        testCase.verifyEqual(data.discreteController.Ts, 1 / 200, ...
            "AbsTol", 1.0e-12);
        testCase.verifyEqual( ...
            data.discreteController.Kp, ...
            double(data.proportionalGain));
        testCase.verifyEqual( ...
            data.discreteController.Ki, ...
            double(data.integralGain));
        testCase.verifyEqual( ...
            data.discreteController.Kd, ...
            double(data.derivativeGain));
        end

        function generatedCodeMatchesSimulinkThroughLimitingAndRecovery(testCase)
        root=fileparts(which('setup_sys_id_paths'));
        cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor','config.json'));
        folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
        cfg.closedLoopMCUProject.path=folder.Folder;
        generator=controller_design.codegen.PidControllerCodeGenerator();
        data=generator.prepare_controller_data(cfg,struct('PidController',pid(2,3,.05,.02)));
        result=generator.run(cfg,data);
        testCase.verifyTrue(result.Verification.Passed);
        testCase.verifyTrue(all(structfun(@(value) value,result.Verification.Coverage)));
        testCase.verifyTrue(isfile(fullfile(result.Path,'controller_generated_api.c')));
        testCase.verifyTrue(isfile(fullfile(result.Path,'controller_verification.mat')));
        % Corrupt the actual generated API and prove that replay rejects it.
        modelPath=fullfile(tempdir,'sys_id_simulink_pid_codegen','model',data.modelName+".slx");
        load_system(modelPath);
        cleanup=onCleanup(@() close_system(data.modelName,0));
        adapterPath=fullfile(result.Path,'controller_generated_api.c');
        source=string(fileread(adapterPath));
        source=replace(source,"return "+data.modelName+"_Y.command;","return 0.0f;");
        file=fopen(adapterPath,'w');
        fprintf(file,'%s',source);
        fclose(file);
        limits=[signals.ActuatorInput.lower_limit(cfg.actuators), ...
            signals.ActuatorInput.upper_limit(cfg.actuators)];
        testCase.verifyError(@() controller_design.codegen.PidGeneratedCodeVerifier.run( ...
            data,result.Path,limits,cfg.controller.generatedCodeVerification), ...
            'ControllerVerification:Failed');

        end

        function replayComparisonRejectsMismatchNonfiniteAndLimitViolation(testCase)
        settings=struct('absoluteToleranceOutputSpanFraction',1e-6,'relativeTolerance',1e-5);
        compare=@(expected,actual) controller_design.codegen.PidGeneratedCodeVerifier.compare( ...
            expected,actual,[-230 230],settings);
        matching=compare([0 100],[1e-5 100.0001]);
        mismatch=compare([0 100],[0 101]);
        nonfinite=compare([0 100],[0 NaN]);
        outside=compare([0 231],[0 231]);
        testCase.verifyTrue(matching.Passed);
        testCase.verifyFalse(mismatch.Passed);
        testCase.verifyFalse(nonfinite.Passed);
        testCase.verifyFalse(outside.Passed);
        testCase.verifyError(@() compare([0 1],0),'ControllerVerification:SampleCount');
        end

        function rendersFirmwareAdapterSourceTemplate(testCase)
        outputFolder = string(tempname);
        mkdir(outputFolder);
        cleanup = onCleanup(@() rmdir(outputFolder, "s"));
        writer = controller_design.codegen.PidFirmwareAdapterWriter();

        writer.write(outputFolder, "example_pid_model");

        sourceText = string(fileread(fullfile( ...
            outputFolder, ...
            "controller_generated_api.c")));
        testCase.verifyTrue(contains( ...
            sourceText, "#include ""example_pid_model.h"""));
        testCase.verifyTrue(contains( ...
            sourceText, "example_pid_model_initialize();"));
        testCase.verifyTrue(contains( ...
            sourceText, "example_pid_model_step();"));
        testCase.verifyFalse(contains(sourceText, "{{MODEL_NAME}}"));
        testCase.verifyTrue(contains(sourceText, "example_pid_model_U.output = output;"));
        testCase.verifyFalse(contains(sourceText, "velocity"));
        end
    end
end
