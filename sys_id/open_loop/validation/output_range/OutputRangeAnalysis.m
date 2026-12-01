classdef OutputRangeAnalysis
    properties (Constant)
        SettledWindowCount = 2
    end
    properties (Access = private)
        Policy
        Config
        Protocol
        OutputSanity
        SystemDynamics
        NoiseProfile
    end
    methods (Static)
        function policy = validation_policy(rangePolicy)
        policy = struct('Policy',rangePolicy,'Analysis',@OutputRangeAnalysis.for_validation);
        end

        function analysis = for_validation(policy,cfg,protocol,dynamics,noise,sanity)
        shared = struct('SettlingTime',max([dynamics.SettlingTime]));
        analysis = OutputRangeAnalysis(policy,cfg,protocol,shared,noise,sanity);
        end
    end

    methods
        function obj = OutputRangeAnalysis(policy,cfg,protocol,systemDynamics,noiseProfile,outputSanity)
        obj.Policy=policy;
        obj.Config=cfg;
        obj.Protocol=protocol;
        obj.SystemDynamics=systemDynamics;
        obj.NoiseProfile=noiseProfile;
        obj.OutputSanity=outputSanity;
        end

        function plan = plan(obj)
        cfg=obj.Config;
        stats=obj.NoiseProfile.SegmentStats;
        window=min([stats.SteadyEndIndex]-[stats.SteadyStartIndex]+1);
        validateattributes(window,{'numeric'},{'scalar','integer','>=',NoiseProfilePolicy.MinimumWindowSamples});
        settling=ceil(obj.SystemDynamics.SettlingTime*cfg.mcu.sampleRateHz);
        levels=obj.Policy.input_levels(cfg,OutputRangePolicy.InputStepFraction);
        maximumHold=max(obj.OutputSanity.PlateauEnds-obj.OutputSanity.PlateauStarts+1);
        minimumHold=settling+obj.SettledWindowCount*window;
        assert(maximumHold>=minimumHold,'OutputRange:HoldBudgetTooShort', ...
            'Recorded sanity holds must cover fitted settling and both observation windows.');
        tolerance=max(obj.NoiseProfile.Metrics.NoiseBand, ...
            eps(max(1,obj.NoiseProfile.Metrics.ResponseSpan)));
        plan=struct('InputLevels',levels,'HoldDescription',"measured settling",'SettlingSampleCount',settling, ...
            'MinimumHoldSampleCount',minimumHold,'MaximumHoldSampleCount',maximumHold, ...
            'WindowSampleCount',window,'Tolerance',tolerance);
        end

        function check = assess_hold(obj,values)
        plan=obj.plan();
        check=struct('Passed',false,'TimedOut',false,'MaximumWindowDrift',NaN, ...
            'WindowMeanChange',NaN,'MaximumWindowSpread',NaN);
        if numel(values)>=plan.MinimumHoldSampleCount
            values=values(end-obj.SettledWindowCount*plan.WindowSampleCount+1:end);
            windows=PlateauAnalysis.summarize(reshape(values,plan.WindowSampleCount,obj.SettledWindowCount));
            check.MaximumWindowDrift=max(windows.DriftSpan);
            check.WindowMeanChange=range(windows.Mean);
            check.MaximumWindowSpread=max(windows.Span);
            check.Passed=check.MaximumWindowDrift<=plan.Tolerance && ...
                check.WindowMeanChange<=plan.Tolerance && check.MaximumWindowSpread<=2*plan.Tolerance;
        end
        check.TimedOut=~check.Passed && numel(values)>=plan.MaximumHoldSampleCount;
        end

        function result = analyze(obj,raw)
        cfg=obj.Config;
        acquisition.RunValidator.validate_acquisition(raw,raw.u,obj.Protocol,cfg.mcu.sampleRateHz, ...
            "continuous output range staircase");
        acquisition.RunValidator.validate_output_sanity(raw,"continuous output range staircase",cfg,1);
        plan=obj.plan();
        [levels,starts,ends]=signals.StaircaseInput.observed(raw.u,1);
        counts=ends-starts+1;
        required=plan.SettlingSampleCount+obj.SettledWindowCount*plan.WindowSampleCount;
        assert(all(counts>=required),'OutputRange:InsufficientSteadySamples', ...
            'Every command hold needs fitted settling plus %d measured windows of %d samples. Capture one continuous staircase; short restarted runs cannot establish steady output.', ...
            obj.SettledWindowCount,plan.WindowSampleCount);
        output=double(signals.RunData.primary_output(raw));
        bounds=[ends-obj.SettledWindowCount*plan.WindowSampleCount+1,ends];
        medians=zeros(size(levels));
        drift=zeros(size(levels));meanChange=drift;spread=drift;
        for index=1:numel(levels)
            check=obj.assess_hold(output(starts(index):ends(index)));
            medians(index)=median(output(bounds(index,1):bounds(index,2)));
            drift(index)=check.MaximumWindowDrift;
            meanChange(index)=check.WindowMeanChange;
            spread(index)=check.MaximumWindowSpread;
        end
        tolerance=repmat(plan.Tolerance,numel(levels),1);
        passed=drift<=tolerance & meanChange<=tolerance & spread<=2*tolerance;
        checks=table(levels,drift,meanChange,spread,tolerance,passed, ...
            'VariableNames',{'Command','MaximumWindowDrift','WindowMeanChange','MaximumWindowSpread','NoiseBandTolerance','Passed'});
        disp(checks);
        assert(all(passed),'OutputRange:Unsettled', ...
            'Output-range holds did not settle within the measured noise band. Unsettled points cannot qualify as a static characteristic.');
        baseline=output(bounds(1,1):bounds(1,2));
        baselineOutput=median(baseline);
        offsets=medians-baselineOutput;
        [~,strongest]=max(abs(offsets));
        polarity=sign(offsets(strongest));
        firstMeaningful=baselineOutput+polarity* ...
            OutputRangeAnalysis.calculate_minimum_detectable_output_change(baseline,output);
        staircase=struct('Name',"continuous output range staircase", ...
            'InputVector',raw.u(:),'InputValues',levels,'SamplesPerInput',counts, ...
            'InputStartIndices',starts,'InputEndIndices',ends);
        result=struct('RawRun',raw,'SteadySampleBounds',bounds,'SettlingChecks',checks, ...
            'WindowSampleCount',plan.WindowSampleCount,'Staircase',staircase, ...
            'TimeSeconds',signals.RunData.elapsed_time_seconds(raw.t), ...
            'MeasuredInput',raw.u(:),'MeasuredOutput',output, ...
            'DiscoveredInputs',levels,'DiscoveredOutputs',medians, ...
            'InactiveBaselineOutput',baselineOutput,'FirstMeaningfulOutput',firstMeaningful, ...
            'ObservedMinimumPlantOutput',min(medians),'ObservedMaximumPlantOutput',max(medians), ...
            'ResponsePolarity',polarity);
        fprintf('Qualified output range: %.4g to %.4g %s.\n',min(medians),max(medians), ...
            config.SignalConfig.primary_output_units(cfg));
        OutputRangeAnalysis.plot_output_range(result, ...
            config.SignalConfig.primary_input_units(cfg),config.SignalConfig.primary_output_units(cfg));
        end
    end
    methods (Static, Access = private)
        function minimumDetectableOutputChange = calculate_minimum_detectable_output_change( ...
                baselineValues, allOutputValues)
        baselineValues = baselineValues(:);
        baselineRelativeValues = baselineValues - median(baselineValues);
        robustStd = signals.robust_standard_deviation(baselineRelativeValues(:), 1);
        p95AbsoluteDeviation = prctile(abs(baselineRelativeValues), 95);
        observedOutputStep = OutputRangeAnalysis.smallest_nonzero_observed_step(baselineValues);
        allOutputValues = allOutputValues(:);
        outputSpan = max(allOutputValues) - min(allOutputValues);
        numericalFloor = max([ ...
            eps, ...
            1e-9 * max(1, abs(outputSpan)), ...
            1e-12 * max(1, max(abs(allOutputValues)))]);

        minimumDetectableOutputChange = max([ ...
            6 * robustStd, ...
            1.5 * p95AbsoluteDeviation, ...
            2 * observedOutputStep, ...
            numericalFloor]);
        end

        function observedOutputStep = smallest_nonzero_observed_step(values)
        values = unique(sort(values(:)));

        if numel(values) < 2
            observedOutputStep = 0;
            return
        end

        steps = diff(values);
        steps = steps(steps > 0);

        if isempty(steps)
            observedOutputStep = 0;
            return
        end

        observedOutputStep = min(steps);
        end

        function plot_output_range(result, actuatorUnits, outputUnits)
        figure('Name', 'Output Range', 'NumberTitle', 'off');

        responseAxes = subplot(2, 1, 1);
        runStarts = result.Staircase.InputStartIndices;
        runEnds = result.Staircase.InputEndIndices;
        inputColor = [0.45 0.45 0.45];
        hold(responseAxes, 'on');

        yyaxis(responseAxes, 'left');
        for runIndex = 1:numel(runStarts)
            runIndices = runStarts(runIndex):runEnds(runIndex);
            inputLine = stairs( ...
                responseAxes, ...
                result.TimeSeconds(runIndices), ...
                result.MeasuredInput(runIndices), ...
                'Color', ...
                inputColor, ...
                'LineWidth', ...
                1.1);
        end
        ylabel(responseAxes, sprintf('Input (%s)', actuatorUnits));
        responseAxes.YAxis(1).Color = inputLine.Color;

        yyaxis(responseAxes, 'right');
        for runIndex = 1:numel(runStarts)
            runIndices = runStarts(runIndex):runEnds(runIndex);
            outputLine = plot( ...
                responseAxes, ...
                result.TimeSeconds(runIndices), ...
                result.MeasuredOutput(runIndices), ...
                'b', ...
                'LineWidth', ...
                1.3);
        end
        ylabel(responseAxes, sprintf('Output (%s)', outputUnits));
        responseAxes.YAxis(2).Color = outputLine.Color;

        for runIndex = 2:numel(runStarts)
            boundaryTime = mean(result.TimeSeconds([ ...
                runStarts(runIndex) - 1, ...
                runStarts(runIndex)]));
            xline( ...
                responseAxes, ...
                boundaryTime, ...
                '--', ...
                'Color', ...
                [0.65 0.65 0.65], ...
                'HandleVisibility', ...
                'off');
        end

        title(responseAxes, ...
            'Continuous Staircase Response');
        xlabel(responseAxes, ...
            'Measured elapsed time (s); dashed lines mark command changes');
        grid(responseAxes, 'on');

        subplot(2, 1, 2);
        plot( ...
            result.DiscoveredInputs, ...
            result.DiscoveredOutputs, ...
            'r-o', ...
            'LineWidth', ...
            2, ...
            'MarkerFaceColor', ...
            'r', ...
            'MarkerSize', ...
            6);
        yline(result.ObservedMaximumPlantOutput, '--k', 'Observed max');
        yline(result.ObservedMinimumPlantOutput, '--k', 'Observed min');
        yline(result.FirstMeaningfulOutput, ':k', 'First meaningful output');
        title('Static Characteristic: Command vs Steady-State Output');
        xlabel(sprintf('Actuator input command (%s)', actuatorUnits));
        ylabel(sprintf('Terminal steady-state output (%s)', outputUnits));
        grid on;
        end
    end
end
