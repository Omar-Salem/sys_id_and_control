classdef ControllerReuseTest < matlab.unittest.TestCase
    methods (Test)
        function selectsFamiliesUsingUnitNeutralMetrics(testCase)
        first=struct('Candidate',struct('Name',"A",'Family',"one"), ...
            'Tuning',struct('Completed',true,'Error',2,'Mean',1));
        second=first; second.Candidate.Name="B"; second.Tuning.Error=1;
        third=first; third.Candidate.Name="C"; third.Candidate.Family="two";
        [ranking,finalists]=controller_design.ControllerCandidateSelection.select( ...
            [first second third],'Error','Mean');
        testCase.verifyEqual(finalists,[2;3]);
        testCase.verifyEqual(ranking.Candidate,["B";"A";"C"]);
        end

        function incompleteResponsesCannotReceiveFiniteTrackingScore(testCase)
        result=controller_design.robustness.ControllerResponseMetrics.tracking( ...
            [0;1],[0;2],[0;1],[false;true],false,[10;20],100,[.001;.002],[0;1]);
        testCase.verifyEqual(result.WorstSettledError,Inf);
        testCase.verifyEqual(result.CommandVariation,.1,'AbsTol',1e-12);
        testCase.verifyEqual(result.SolverFailures,1);
        end

        function referenceGovernorWorksWithoutPlantData(testCase)
        position=0; rate=0;
        for index=1:200
            [position,nextRate,acceleration]=controller_design.ReferenceGovernor.step(position,rate,1,.02,1,2);
            testCase.verifyLessThanOrEqual(abs(nextRate),1+eps);
            testCase.verifyLessThanOrEqual(abs(acceleration),2+1e-12);
            rate=nextRate;
        end
        testCase.verifyEqual(position,1,'AbsTol',1e-12);
        testCase.verifyEqual(rate,0,'AbsTol',1e-12);
        end
    end
end
