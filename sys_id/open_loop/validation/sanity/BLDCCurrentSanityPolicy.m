classdef BLDCCurrentSanityPolicy
    % Bound command-induced startup current by the measured operating envelope.
    methods (Static)
        function required = repeatability_required(profile)
        required = profile == "PoweredRepeatability";
        end

        function policy = powered_repeatability(cfg, sanity)
        baseline = sanity.SteadyMedians(sanity.InputLevels == signals.ActuatorInput.lower_limit(cfg.actuators));
        assert(~isempty(baseline), 'Repeatability:MissingIdleEvidence', ...
            'Powered repeatability requires measured motor-off current.');
        threshold = median(baseline)+sanity.Metrics.ResponseFloor;
        commands = unique(sanity.InputLevels);
        powered = false(size(commands));
        for index = 1:numel(commands)
            holds = sanity.InputLevels == commands(index);
            repeated = nnz(holds)>=2 || commands(index)==max(commands);
            powered(index) = repeated && all(sanity.SteadyMedians(holds)>threshold);
        end
        first = find(~powered,1,'last')+1;
        assert(~isempty(first) && numel(commands)-first>=1, ...
            'Repeatability:PoweredRangeUnresolved', ...
            'At least two contiguous levels must show powered current on every staircase approach; only the turnaround may have one hold.');
        lower = commands(first);
        upper = commands(end);
        fprintf('Measured powered command range: %.0f to %.0f us; idle-response threshold %.4g mA.\n', ...
            lower,upper,threshold);
        policy = BLDCCurrentRepeatabilityPolicy(upper,lower,lower);
        end

        function result = assess(evidence)
        result = OutputSanityAnalysis.assess_deltas(evidence);
        candidates = result.RejectedDeltaIndices;
        accepted = false(size(candidates));
        output = evidence.Output;
        tolerance = max(evidence.NoiseBand, evidence.ObservedOutputStep);
        idle = evidence.SteadyMedians(evidence.InputLevels == evidence.RestCommand);
        for index = 1:numel(candidates)
            sample = candidates(index);
            plateau = find(evidence.PlateauStarts <= sample+1, 1, 'last');
            if plateau <= 1 || sample+1 >= evidence.SteadyStarts(plateau)
                continue
            end
            previous = evidence.SteadyMedians(plateau-1);
            target = evidence.SteadyMedians(plateau);
            direction = sign(target-previous);
            commandDirection = sign(evidence.InputLevels(plateau)-evidence.InputLevels(plateau-1));
            upper = max(previous,target);
            startup = ~isempty(idle) && abs(previous-median(idle)) <= tolerance && ...
                target > median(idle)+tolerance && commandDirection > 0;
            if startup
                upper = max(evidence.SteadyMedians);
            end
            endpoints = output(sample:sample+1);
            steady = output(evidence.SteadyStarts(plateau):evidence.SteadyEnds(plateau));
            halves = floor(numel(steady)/2);
            settled = halves >= 1 && abs(median(steady(1:halves))- ...
                median(steady(halves+1:end))) <= tolerance;
            accepted(index) = settled && direction == commandDirection && ...
                sign(diff(endpoints)) == direction && ...
                all(endpoints >= min(previous,target)-tolerance & ...
                    endpoints <= upper+tolerance);
        end
        result.AcceptedTransitionIndices = candidates(accepted);
        result.RejectedDeltaIndices = candidates(~accepted);
        result.Passed = isempty(result.RejectedDeltaIndices);
        end

        function result = run(rawRun, cfg)
        current = find(string({cfg.outputs.name}) == "currentMilliamps");
        assert(isscalar(current), 'OutputSanity:CurrentChannel', ...
            'ESC current sanity requires exactly one filtered current channel.');
        cfg.outputs = cfg.outputs(current);
        rawRun.y = rawRun.y(:,current);
        result = OutputSanityAnalysis(cfg).analyze_observed(rawRun, @BLDCCurrentSanityPolicy.assess);
        end
    end
end
