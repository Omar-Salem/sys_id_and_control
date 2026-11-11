classdef MotorValidationWorkflowTest < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function prepareEnvironment(testCase)
        setup_sys_id_paths;
        testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture( ...
            fileparts(which('setup_sys_id_paths'))));
        previousVisibility = get(groot, 'DefaultFigureVisible');
        existingFigures = findall(groot, 'Type', 'figure');
        testCase.addTeardown(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        testCase.addTeardown(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        end
    end

    methods (Test)
        function rejectsDiagnosticChannelBeforeAcquisition(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/dc_motor/config.json');
        acquire = @(~, ~, ~, ~) error('Test:UnexpectedAcquisition', ...
            'Diagnostic channels must not be used for operational validation.');
        testCase.verifyError(@() run_motor_validation(cfg, 2, acquire), ...
            'MotorValidation:InvalidChannelPairs');
        end

        function isolatedMotorsThenBothRouteEveryAcquisitionCorrectly(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/self_balancing/config.json');
        selections = {1, 2, [1 2]};
        labels = ["Motor A only", "Motor B only", "Simultaneous"];
        gains = [0.25 0.35];
        calls = zeros(1, 3);
        caseResult = [];
        for caseIndex = 1:numel(selections)
            selected = selections{caseIndex};
            captured = evalc(['caseResult = run_motor_validation(cfg, selected, @simulate, ' ...
                'ActuatorIndices=selected, Label=labels(caseIndex), ThrowOnFailure=false);']);
            testCase.assertTrue(caseResult.Passed, captured);
            testCase.verifyEqual(caseResult.Label, labels(caseIndex));
            testCase.verifyEqual(caseResult.ActuatorIndices, selected);
            testCase.verifyEqual(caseResult.ValidatedOutputIndices, selected);
            testCase.verifyEqual(caseResult.Protocol.commandColumnCount, 2);
            testCase.verifyEqual(caseResult.Protocol.outputColumnCount, numel(cfg.outputs));
            testCase.verifyEqual(numel(caseResult.OutputSanity), numel(selected));
            testCase.verifyEqual([caseResult.SystemDynamics.Gain], gains(selected), 'AbsTol', 0.005);
            stageRuns = struct2cell(caseResult.RawRuns);
            testCase.verifyEqual(calls(caseIndex), sum(cellfun(@numel, stageRuns)));
            raw = caseResult.RawRuns.OutputSanity{1};
            for channel = 1:numel(selected)
                testCase.verifyEqual(caseResult.OutputSanity(channel).MeasuredInput, raw.u(:, selected(channel)));
                testCase.verifyEqual(caseResult.OutputSanity(channel).MeasuredOutput, raw.y(:, selected(channel)));
            end
        end
        sanityFigure = findall(groot, 'Type', 'figure', ...
            'Name', 'Output Sanity Staircase [Simultaneous]');
        testCase.assertNumElements(sanityFigure, 1);
        panels = findall(sanityFigure, 'Type', 'uipanel');
        testCase.assertNumElements(panels, numel(selected));
        testCase.verifyEqual(sort(string({panels.Title})), ...
            sort(string({cfg.outputs(selected).name})));
        for panel = panels.'
            axesHandle = findall(panel, 'Type', 'axes');
            testCase.assertNumElements(axesHandle, 1);
            testCase.verifyNumElements(axesHandle.YAxis, 2);
        end
        testCase.verifyEqual(calls, repmat(calls(1), 1, 3));

            function rawRun = simulate(fullCfg, protocol, commands, ~)
                calls(caseIndex) = calls(caseIndex) + 1;
                testCase.assertEqual(protocol.commandColumnCount, 2);
                testCase.assertEqual(size(commands, 2), 2);
                inactive = setdiff(1:2, selected);
                testCase.assertEqual(commands(:, inactive), zeros(size(commands, 1), numel(inactive)));
                rawRun = MotorValidationWorkflowTest.simulate_response(fullCfg, commands, calls(caseIndex));
                % The stopped wheel must not be subjected to a "not stuck" gate.
                rawRun.y(:, inactive) = 0;
            end
        end

        function failedCaseRetainsRawDataAndLabelsItsPlot(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/self_balancing/config.json'); %#ok<NASGU> Used by evalc.
        capturedRaw = [];
        result = [];
        captured = evalc(['result = run_motor_validation(cfg, 1, @simulate, ' ...
            'ActuatorIndices=1, Label="Motor A only", ThrowOnFailure=false);']);
        testCase.verifySubstring(captured, 'OutputSanity:ChecksFailed');
        testCase.verifyFalse(result.Passed);
        testCase.verifyEqual(result.Failure.Stage, "OutputSanity");
        testCase.verifyEqual(result.Failure.Identifier, "OutputSanity:ChecksFailed");
        testCase.verifyEqual(result.RawRuns.OutputSanity, {capturedRaw});
        testCase.verifyEmpty(result.RawRuns.SystemDynamics);
        names = string(get(findall(groot, 'Type', 'figure'), 'Name'));
        testCase.verifyTrue(any(contains(names, 'Motor A only: motorAVelocity')));

            function rawRun = simulate(fullCfg, ~, commands, ~)
                rawRun = MotorValidationWorkflowTest.simulate_response(fullCfg, commands, 1);
                rawRun.y(:, 1) = 0;
                capturedRaw = rawRun;
            end
        end

        function bothMotorsShareAcquisitionsAndKeepIndependentResults(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/self_balancing/config.json');
        cfg.actuators(2).lowerLimit = round(cfg.actuators(1).lowerLimit / 2);
        cfg.actuators(2).upperLimit = round(cfg.actuators(1).upperLimit / 2);
        calls = 0;
        result = [];
        captured = evalc('result = run_motor_validation(cfg, [1 2], @simulate);');
        testCase.verifySubstring(captured, 'motorAVelocity');
        testCase.verifySubstring(captured, 'motorBVelocity');
        testCase.verifyNumElements(strfind(captured, 'OUTPUT SANITY ACQUISITION'), 1);
        testCase.verifyNumElements(strfind(captured, 'OUTPUT SANITY RESULTS'), 1);
        testCase.verifyEmpty(strfind(captured, 'OUTPUT SANITY STAIRCASE'));
        testCase.verifyLessThan(strfind(captured, 'Acquisition complete.'), ...
            strfind(captured, 'OUTPUT SANITY RESULTS'));
        testCase.verifyNumElements(strfind(captured, 'OUTPUT RANGE ACQUISITION'), 1);
        testCase.verifyNumElements(strfind(captured, 'PLANT OUTPUT RANGE'), 2);
        rangeRuns = result.RawRuns.OutputRange;
        for channel = 1:2
            expectedOutput = cellfun(@(rawRun) rawRun.y(:, channel), rangeRuns, 'UniformOutput', false);
            testCase.verifyEqual(result.OutputRange(channel).MeasuredOutput, vertcat(expectedOutput{:}));
        end
        testCase.verifyLessThan(max(strfind(captured, 'SAMPLE RATE AUDIT')), ...
            min(strfind(captured, 'OUTPUT NOISE PROFILE')));
        testCase.verifyEqual(result.Protocol.commandColumnCount, 2);
        testCase.verifyEqual(result.Protocol.outputColumnCount, numel(cfg.outputs));
        testCase.verifyTrue(all([result.OutputSanity.Passed]));
        testCase.verifyTrue(all([result.NoiseProfile.SignalIsClean]));
        testCase.verifyTrue(all([result.SampleRateAudit.Passed]));
        testCase.verifyEqual([result.SystemDynamics.Gain], [0.25 0.35], 'AbsTol', 0.005);
        testCase.verifyEqual([result.SystemDynamics.Tau], [0.04 0.06], 'AbsTol', 0.005);
        testCase.verifyEqual(numel(result.Repeatability), 2);
        testCase.verifyEqual(numel(result.OutputRange), 2);

        raw = result.RawRuns.OutputSanity{1};
        testCase.verifyEqual(result.OutputSanity(1).MeasuredOutput, raw.y(:, 1));
        testCase.verifyEqual(result.OutputSanity(2).MeasuredOutput, raw.y(:, 2));
        testCase.verifySize(raw.y, [size(raw.u, 1) numel(cfg.outputs)]);
        testCase.verifyEqual(raw.y(:, 3), repmat(0.123, size(raw.y, 1), 1));
        testCase.verifyEqual(numel(result.RawRuns.Repeatability), 5);
        stageRuns = struct2cell(result.RawRuns);
        testCase.verifyEqual(calls, sum(cellfun(@numel, stageRuns)));
        testCase.verifyEqual(calls, 1 + 1 + 1 + 5 + numel(result.RawRuns.OutputRange));
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        for channel = 1:2
            testCase.verifyEqual(result.OutputRange(channel).DiscoveredInputs([1 end]), limits(channel, :).');
            rangeInputs = cellfun(@(rawRun) rawRun.u, result.OutputRange(channel).RawRuns, 'UniformOutput', false);
            testCase.verifyEqual(result.OutputRange(channel).MeasuredInput, vertcat(rangeInputs{:}));
            testCase.verifyEqual(result.Repeatability(channel).AppliedInput, ...
                result.RawRuns.Repeatability{1}.u(:, channel));
        end

            function rawRun = simulate(fullCfg, protocol, commands, ~)
                calls = calls + 1;
                testCase.assertEqual(size(commands, 2), 2);
                testCase.assertEqual(protocol.outputColumnCount, numel(cfg.outputs));
                limits = signals.ActuatorInput.configured_input_limits(fullCfg.actuators);
                testCase.verifyGreaterThanOrEqual(double(min(commands, [], 1)), limits(:, 1).');
                testCase.verifyLessThanOrEqual(double(max(commands, [], 1)), limits(:, 2).');
                rawRun = MotorValidationWorkflowTest.simulate_response(fullCfg, commands, calls);
            end
        end

        function secondWheelFailureCannotBeHiddenByHealthyFirstWheel(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/self_balancing/config.json');
        calls = 0;
        testCase.verifyError(@() run_motor_validation(cfg, [1 2], @simulate), ...
            'OutputSanity:ChecksFailed');
        testCase.verifyEqual(calls, 1);

            function rawRun = simulate(fullCfg, ~, commands, ~)
                calls = calls + 1;
                rawRun = MotorValidationWorkflowTest.simulate_response(fullCfg, commands, calls);
                rawRun.y(:, 2) = 0;
            end
        end

        function secondMotorFailureNamesCommandAndOutput(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/self_balancing/config.json');
        result = [];
        captured = evalc(['result = run_motor_validation(cfg, [1 2], @simulate, ' ...
            'Label="Both motors simultaneously", ThrowOnFailure=false);']);
        testCase.verifyFalse(result.Passed);
        testCase.verifyEqual(result.Failure.Identifier, "OutputSanity:ChecksFailed");
        testCase.verifySubstring(result.Failure.Message, 'motorBCommand -> motorBVelocity');
        testCase.verifySubstring(result.Failure.Message, 'actuator 2, output 2');
        testCase.verifySubstring(captured, 'motorBCommand -> motorBVelocity');

            function rawRun = simulate(fullCfg, ~, commands, ~)
                rawRun = MotorValidationWorkflowTest.simulate_response(fullCfg, commands, 1);
                rawRun.y(:, 2) = 0;
            end
        end

        function isolatedSpikeNamesConfiguredOutput(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/self_balancing/config.json');
        t = (0:999)';
        y = sin(t/20);
        y(500) = 100;
        rawRun = struct('u', zeros(1000,2), 'y', [sin(t/20), y, zeros(1000,numel(cfg.outputs)-2)]);
        try
            acquisition.RunValidator.validate_output_sanity(rawRun, "named spike", cfg);
            testCase.assertFail('The isolated spike should be rejected.');
        catch exception
            testCase.verifyEqual(exception.identifier, 'SYSID:GrossIsolatedSpike');
            testCase.verifySubstring(exception.message, 'motorBVelocity');
        end
        end

        function singleMotorRetainsAuxiliaryRawOutput(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/dc_motor/config.json');
        result = [];
        captured = evalc('result = run_motor_validation(cfg, 1, @simulate);');
        testCase.verifySubstring(captured, 'Motor validation completed');
        testCase.verifyTrue(result.OutputSanity.Passed);
        testCase.verifyTrue(result.NoiseProfile.SignalIsClean);
        testCase.verifySize(result.OutputSanity.RawRun.y, ...
            [numel(result.OutputSanity.MeasuredOutput), numel(cfg.outputs)]);
        testCase.verifyEqual(result.SystemDynamics.Gain, 0.25, 'AbsTol', 0.005);

            function rawRun = simulate(fullCfg, ~, commands, ~)
                rawRun = MotorValidationWorkflowTest.simulate_response(fullCfg, commands, 1);
            end
        end

        function invalidMappingsFailBeforeAcquisition(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/self_balancing/config.json');
        testCase.verifyError(@() run_motor_validation(cfg, [1 1]), ...
            'MotorValidation:InvalidChannelPairs');
        testCase.verifyError(@() run_motor_validation(cfg, 1), ...
            'MotorValidation:InvalidChannelPairs');
        testCase.verifyError(@() run_motor_validation(cfg, [1 4]), ...
            'MotorValidation:InvalidChannelPairs');
        testCase.verifyError(@() run_motor_validation(cfg, 1, ActuatorIndices=3), ...
            'MotorValidation:InvalidChannelPairs');
        testCase.verifyError(@() run_motor_validation(cfg, [1 2], ActuatorIndices=[2 2]), ...
            'MotorValidation:InvalidChannelPairs');
        end
    end

    methods (Static, Access = private)
        function rawRun = simulate_response(cfg, commands, seed)
        sampleCount = size(commands, 1);
        output = zeros(sampleCount, numel(cfg.outputs));
        gains = [0.25 0.35];
        taus = [0.04 0.06];
        stream = RandStream('mt19937ar', 'Seed', seed);
        for channel = 1:size(commands, 2)
            pole = exp(-1 / (cfg.mcu.sampleRateHz * taus(channel)));
            output(:, channel) = filter(gains(channel)*(1-pole), [1 -pole], commands(:, channel)) ...
                + 0.002 * randn(stream, sampleCount, 1);
        end
        if size(commands, 2) == 1 && numel(cfg.outputs) > 1
            output(:, 2) = output(:, 1);
        elseif numel(cfg.outputs) > size(commands, 2)
            output(:, 3) = 0.123;
            output(:, 4:5) = output(:, 1:2);
        end
        rawRun = struct('t', round((0:sampleCount-1).' * 1e6 / cfg.mcu.sampleRateHz), ...
            'u', commands, 'y', output);
        end
    end
end
