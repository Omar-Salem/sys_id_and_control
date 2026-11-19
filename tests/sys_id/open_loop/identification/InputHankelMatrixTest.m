classdef InputHankelMatrixTest < matlab.unittest.TestCase
    methods (Test)
        function keepsExperimentBoundariesAndVectorOrientation(testCase)
        actual = DataRichnessAnalysis.input_hankel_matrix({1:5; (10:13).'}, 3);
        expected = [1 2 3 10 11; 2 3 4 11 12; 3 4 5 12 13];
        testCase.verifyEqual(actual, expected);
        end

        function stacksChannelsWithinEachExperiment(testCase)
        first = [(1:5).' (11:15).'];
        second = [(21:24).' (31:34).'];
        actual = DataRichnessAnalysis.input_hankel_matrix({first, second}, 2);
        expected = [1 2 3 4 21 22 23; 2 3 4 5 22 23 24; ...
            11 12 13 14 31 32 33; 12 13 14 15 32 33 34];
        testCase.verifyEqual(actual, expected);
        end

        function nativeExcitationRejectsConstantInputs(testCase)
        data = iddata([], ones(100, 1), .01);
        result = DataRichnessAnalysis.input_excitation(data, 8);
        testCase.verifyFalse(result.ExcitationPassed);
        testCase.verifyEqual(result.Degrees, 0);
        testCase.verifyTrue(isnan(result.JointInputConditionNumber));
        end

        function nativeExcitationPreservesExperimentBoundaries(testCase)
        state = rng; cleanup = onCleanup(@() rng(state));
        rng(42);
        data = iddata([], {randn(160, 1); randn(200, 1)}, .01);
        result = DataRichnessAnalysis.input_excitation(data, 12);
        [degrees, tested] = pexcit(detrend(data, 0), 12);
        testCase.verifyEqual(result.Degrees, degrees);
        testCase.verifyEqual(result.MaximumTestedOrder, tested);
        testCase.verifyTrue(result.ExcitationPassed);
        end

        function duplicateInputsPassIndividuallyButFailJointTest(testCase)
        state = rng; cleanup = onCleanup(@() rng(state));
        rng(42); u = randn(200, 1);
        result = DataRichnessAnalysis.input_excitation(iddata([], [u u], .01), 10);
        testCase.verifyTrue(result.ExcitationPassed);
        testCase.verifyFalse(result.JointInputFullRank);
        testCase.verifyEqual(result.JointInputConditionNumber, Inf);
        end

        function independentInputsPassBothTests(testCase)
        state = rng; cleanup = onCleanup(@() rng(state));
        rng(42);
        data = iddata([], {randn(200, 2);randn(240, 2)}, .01);
        result = DataRichnessAnalysis.input_excitation(data, 10);
        testCase.verifyTrue(result.ExcitationPassed);
        testCase.verifyTrue(result.JointInputFullRank);
        testCase.verifyLessThan(result.JointInputConditionNumber, 10);
        end

        function singleToneDoesNotExciteHigherOrders(testCase)
        t = (0:299)'*.01;
        result = DataRichnessAnalysis.input_excitation(iddata([], sin(2*pi*5*t), .01), 8);
        testCase.verifyEqual(result.Degrees, 2);
        testCase.verifyFalse(result.ExcitationPassed);
        end

        function insufficientTestableOrderCannotPass(testCase)
        result = DataRichnessAnalysis.input_excitation(iddata([], (1:10)', .01), 8);
        testCase.verifyFalse(result.ExcitationPassed);
        testCase.verifyLessThan(result.MaximumTestedOrder, 8);
        end

        function acceptsExactlyOneHankelColumn(testCase)
        testCase.verifyEqual(DataRichnessAnalysis.input_hankel_matrix({[3; 5; 7]}, 3), ...
            [3; 5; 7]);
        end
    end
end
