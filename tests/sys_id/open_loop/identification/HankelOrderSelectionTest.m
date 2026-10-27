classdef HankelOrderSelectionTest < matlab.unittest.TestCase
    methods (Test)
        function comparableStatesRetainSelectedModelOrder(testCase)
        result = DataRichnessAnalysis.select_order([.0011083;.00092926]);
        testCase.verifyEqual(result.EstimatedOrder,2);
        testCase.verifyEqual(result.CandidateOrders,[1;2]);
        testCase.verifyFalse(result.OrderReductionSupported);
        testCase.verifyTrue(contains(result.OrderSelectionReason,'retain all states'));
        end

        function clearGapStillSupportsReduction(testCase)
        result = DataRichnessAnalysis.select_order([1;.8;.01]);
        testCase.verifyEqual(result.EstimatedOrder,2);
        testCase.verifyTrue(result.OrderReductionSupported);
        end

        function candidateRangeIncludesCumulativeThresholdOrder(testCase)
        result = DataRichnessAnalysis.select_order([1;.3;.1;.05]);
        testCase.verifyGreaterThanOrEqual(result.CumulativeHankelSingularValues(result.CandidateOrders(end)),.95);
        testCase.verifyTrue(ismember(result.EstimatedOrder,result.CandidateOrders));
        end

        function singleStateNeedsNoReduction(testCase)
        result = DataRichnessAnalysis.select_order(1);
        testCase.verifyEqual(result.EstimatedOrder,1);
        testCase.verifyEqual(result.CandidateOrders,1);
        end

        function unusableValuesStillFail(testCase)
        for values = {[],[0;0],[1;NaN],[1;-.1]}
            testCase.verifyError(@() DataRichnessAnalysis.select_order(values{1}), ...
                'SYSID:HankelSingularValueFailed');
        end
        end
    end
end
