classdef EscCurrentSanityPolicy
    % Bound command-induced startup current by the measured operating envelope.
    methods (Static)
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
        result = OutputSanityAnalysis(cfg).analyze_observed(rawRun, @EscCurrentSanityPolicy.assess);
        end
    end
end
