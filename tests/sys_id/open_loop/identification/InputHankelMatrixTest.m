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

        function acceptsExactlyOneHankelColumn(testCase)
        testCase.verifyEqual(DataRichnessAnalysis.input_hankel_matrix({[3; 5; 7]}, 3), ...
            [3; 5; 7]);
        end
    end
end
