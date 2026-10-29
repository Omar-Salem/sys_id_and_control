classdef NonlinearControllerRobustnessChecker
    methods (Static)
        function result = run(scenarios,simulate,requirements)
        result=controller_design.robustness.NonlinearRobustnessAnalyzer.run(scenarios,simulate);
        passed=false(numel(result.Runs),1);
        errors=inf(numel(result.Runs),1);
        timings=inf(numel(result.Runs),1);
        for index=1:numel(result.Runs)
            response=result.Runs{index};
            if isempty(response), continue; end
            errors(index)=response.(requirements.ErrorField);
            timings(index)=response.MaximumUpdateSeconds;
            minimum=response.(requirements.MinimumField);
            maximum=response.(requirements.MaximumField);
            passed(index)=response.Completed && response.SolverFailures==0 && ...
                isfinite(errors(index)) && errors(index)<=requirements.MaximumSettledError && ...
                isfinite(minimum) && minimum>=requirements.MinimumOutput && ...
                isfinite(maximum) && maximum<=requirements.MaximumOutput;
        end
        result.ScenarioPassed=passed;
        result.ControllerIsRobust=~isempty(passed) && all(passed);
        worstError=Inf; maximumUpdate=Inf;
        if ~isempty(errors)
            worstError=max(errors);
            maximumUpdate=max(timings);
        end
        result.(requirements.ErrorField)=worstError;
        result.MaximumUpdateSeconds=maximumUpdate;
        end
    end
end
