classdef DeadzoneDiscovery
    properties (Access = private)
        Policy
        Config
        Planner
        Acquisition
        Analysis
    end

    methods
        function obj = DeadzoneDiscovery(policy, cfg, protocol, systemDynamics, acquireRun)
        arguments
            policy
            cfg
            protocol
            systemDynamics
            acquireRun (1,1) function_handle
        end

        obj.Policy = policy;
        obj.Config = cfg;
        obj.Planner = DeadzonePlanner(policy, cfg, systemDynamics);
        obj.Acquisition = DeadzoneAcquisition(policy, cfg, protocol, acquireRun);
        obj.Analysis = DeadzoneAnalysis(policy.measurement_config(cfg));
        end

        function deadzone = run(obj)
        plan = obj.Planner.run();
        results = repmat(obj.Analysis.empty_result(), plan.ResultCount, 1);
        runSummaries = cell(plan.ResultCount, 1);
        searchSummaries = cell(0,1);
        searchResults = repmat(obj.Analysis.empty_result(),0,1);
        resultIndex = 0;

        for sweepIndex = 1:plan.SweepCount
            sweep = plan.Sweeps(sweepIndex);
            obj.Analysis.print_header(plan, sweep);

            for runIndex = 1:plan.Profile.RepeatCount
                resultIndex = resultIndex + 1;
                fprintf('\n%s sweep %.0f/%.0f\n', ...
                    char(sweep.Name), runIndex, plan.Profile.RepeatCount);
                [runSummaries{resultIndex}, results(resultIndex), searches, searchRows] = ...
                    obj.run_sweep(plan, sweep, runIndex);
                searchSummaries = [searchSummaries;searches]; %#ok<AGROW>
                searchResults = [searchResults;searchRows]; %#ok<AGROW>
                obj.Analysis.print_run_summary(results(resultIndex));
            end
        end

        deadzone = obj.Analysis.summarize(plan, results, runSummaries,searchResults,searchSummaries);
        deadzone.Timing = plan.Timing;
        obj.Policy.handle_result(obj.Config, deadzone);
        end
    end

    methods (Access = private)
        function [summary, result, searches, searchRows] = run_sweep(obj, plan, sweep, runIndex)
        searches = cell(0,1);
        searchRows = repmat(obj.Analysis.empty_result(),0,1);
        levelCount = numel(sweep.InputLevels);
        searchSettings = sweep.SearchSettings;
        confirmationCount = plan.Profile.ConfirmationCount;
        peakIndex = min(levelCount, 1 + searchSettings.SearchChunkCount);

        while true
            obj.Analysis.print_sweep_progress( ...
                "search", sweep.InputLevels(peakIndex), peakIndex);
            searchPlan = obj.Planner.search_sequence( ...
                plan, sweep, peakIndex, runIndex);
            searchSummary = obj.Acquisition.run_sequence(searchPlan);
            fprintf("analyzing...");
            searchResult = obj.Analysis.analyze_search( ...
                searchSummary, sweep, searchSettings);
            entry = obj.Analysis.make_result(runIndex,sweep.InputLevels(peakIndex),searchResult.Threshold,sweep);
            if isfinite(searchResult.BreakawayIndex)
                entry.UpBreakawayCommand = sweep.InputLevels(searchResult.BreakawayIndex);
            end
            searches{end+1,1} = searchSummary;
            searchRows(end+1,1) = entry;
            fprintf("done\n");

            if isfinite(searchResult.BreakawayIndex) || peakIndex == levelCount
                break
            end
            peakIndex = min( ...
                levelCount, peakIndex + searchSettings.SearchChunkCount);
        end

        if ~isfinite(searchResult.BreakawayIndex)
            summary = searchSummary;
            result = obj.Analysis.make_result( ...
                runIndex, sweep.InputLevels(peakIndex), ...
                searchResult.Threshold, sweep);
            return
        end

        peakIndex = min( ...
            levelCount, searchResult.BreakawayIndex + confirmationCount);
        while true
            obj.Analysis.print_sweep_progress( ...
                "final", sweep.InputLevels(peakIndex), 2 * peakIndex);
            finalPlan = obj.Planner.final_sequence( ...
                plan, sweep, peakIndex, runIndex);
            summary = obj.Acquisition.run_sequence(finalPlan);
            fprintf("analyzing...");
            threshold = obj.Analysis.movement_threshold( ...
                summary.Samples{1}, sweep.OneStepOutput, ...
                searchSettings.NoiseSigmaMultiplier);
            result = obj.Analysis.analyze_final( ...
                summary, runIndex, threshold, sweep, confirmationCount);
            fprintf("done\n");

            if (isfinite(result.UpBreakawayCommand) && ...
                    isfinite(result.DownHoldCommand)) || peakIndex == levelCount
                return
            end
            peakIndex = min(levelCount, peakIndex + confirmationCount);
        end
        end
    end
end
