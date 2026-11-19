classdef HankelOrderSelectionTest < matlab.unittest.TestCase
    methods (Test)
        function comparableStatesRetainSelectedModelOrder(testCase)
        result = DataRichnessAnalysis.select_order(HankelOrderSelectionTest.model([1;.9]));
        testCase.verifyEqual(result.EstimatedOrder, 2);
        testCase.verifyEqual(result.CandidateOrders, [1;2]);
        testCase.verifyFalse(result.OrderReductionSupported);
        end

        function weakStateIsReducedWithoutNarrowingCandidateSearch(testCase)
        model = HankelOrderSelectionTest.model([1;.8;.01]);
        result = DataRichnessAnalysis.select_order(model);
        testCase.verifyClass(result.OrderReduction, 'mor.BalancedTruncation');
        testCase.verifyEqual(result.HankelSingularValues, [1;.8;.01], 'RelTol', 1e-12);
        testCase.verifyEqual(result.EstimatedOrder, 2);
        testCase.verifyEqual(order(result.ReducedOrderModel), 2);
        testCase.verifyEqual(result.CandidateOrders, [1;2;3]);
        testCase.verifyTrue(result.OrderReductionSupported);
        testCase.verifyTrue(isstable(result.ReducedOrderModel));
        testCase.verifyEqual(dcgain(result.ReducedOrderModel), dcgain(model), 'AbsTol', 1e-12);
        end

        function nativeLossPolicyRetainsNinetyFivePercent(testCase)
        result = DataRichnessAnalysis.select_order(HankelOrderSelectionTest.model([1;.3;.1;.05]));
        testCase.verifyEqual(result.EstimatedOrder, 3);
        testCase.verifyEqual(result.MaximumEnergyLoss, .05);
        testCase.verifyEqual(result.CandidateOrders, (1:4)');
        end

        function singleStateNeedsNoReduction(testCase)
        result = DataRichnessAnalysis.select_order(HankelOrderSelectionTest.model(1));
        testCase.verifyEqual(result.EstimatedOrder, 1);
        testCase.verifyEqual(result.CandidateOrders, 1);
        testCase.verifyFalse(result.OrderReductionSupported);
        end

        function zeroResponseStillFails(testCase)
        testCase.verifyError(@() DataRichnessAnalysis.select_order( ...
            HankelOrderSelectionTest.model([0;0])), 'SYSID:HankelSingularValueFailed');
        end
    end

    methods (Static, Access = private)
        function model = model(singularValues)
        count = numel(singularValues);
        rates = (1:count)';
        model = ss(-diag(rates), eye(count), diag(2*rates.*singularValues), zeros(count));
        end
    end
end
