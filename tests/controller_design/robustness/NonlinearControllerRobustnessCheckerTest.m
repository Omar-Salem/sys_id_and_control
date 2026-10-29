classdef NonlinearControllerRobustnessCheckerTest < matlab.unittest.TestCase
    methods (Test)
        function evaluatesPlantNeutralOutputMetrics(testCase)
        scenarios=struct('Name',{"Nominal","Violation"},'Error',{.1,.8});
        result=controller_design.robustness.NonlinearControllerRobustnessChecker.run( ...
            scenarios,@response,requirements());
        testCase.verifyEqual(result.ScenarioPassed,[true;false]);
        testCase.verifyFalse(result.ControllerIsRobust);
        testCase.verifyEqual(result.TrackingError,.8);
        testCase.verifyFalse(result.AnalyticalStabilityCertified);
        end

        function retainsScenarioExceptionsAndContinues(testCase)
        scenarios=struct('Name',{"Failed","Nominal"},'Error',{NaN,.1});
        result=controller_design.robustness.NonlinearControllerRobustnessChecker.run( ...
            scenarios,@response,requirements());
        testCase.verifyEqual(result.ScenarioPassed,[false;true]);
        testCase.verifySubstring(result.Failures(1),"Synthetic solver failure");
        testCase.verifyEqual(result.TrackingError,Inf);
        end

        function emptyEvidenceCannotPass(testCase)
        result=controller_design.robustness.NonlinearControllerRobustnessChecker.run( ...
            struct('Name',{},'Error',{}),@response,requirements());
        testCase.verifyFalse(result.ControllerIsRobust);
        testCase.verifyEqual(result.TrackingError,Inf);
        end
    end
end

function limits = requirements()
limits=struct('ErrorField','TrackingError','MinimumField','MinimumOutput', ...
    'MaximumField','MaximumOutput','MaximumSettledError',.2, ...
    'MinimumOutput',0,'MaximumOutput',1);
end

function result = response(scenario,~)
assert(isfinite(scenario.Error),'Test:SolverFailure','Synthetic solver failure');
result=struct('Completed',true,'SolverFailures',0,'TrackingError',scenario.Error, ...
    'MinimumOutput',0,'MaximumOutput',1,'MaximumUpdateSeconds',.001);
end
