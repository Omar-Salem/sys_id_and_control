classdef PidControllerCodeGeneratorTest < matlab.unittest.TestCase
    methods (Test)
        function preparesSinglePrecisionImplementationAtMcuRate(testCase)
        cfg = struct("mcu", struct("sampleRateHz", 200));
        controller = struct("PidController", pid(2, 3, 0.5, 0.02));
        generator = controller_design.PidControllerCodeGenerator();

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
    end
end
