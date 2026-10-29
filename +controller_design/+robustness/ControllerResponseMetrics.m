classdef ControllerResponseMetrics
    methods (Static)
        function metrics = tracking(output,reference,shaped,steady,completed,command,commandSpan,timings,solverFailures)
        worst=Inf; meanError=Inf;
        if completed
            worst=max(abs(output(steady)-reference(steady)));
            meanError=mean(abs(output-shaped));
        end
        metrics=struct('WorstSettledError',worst,'MeanShapedTrackingError',meanError, ...
            'CommandVariation',sum(abs(diff(command)))/commandSpan, ...
            'MaximumUpdateSeconds',max(timings),'SolverFailures',sum(solverFailures));
        end

        function metrics = scenarios(outcomes,errorField)
        count=numel(outcomes);
        passed=false(count,1); errors=inf(count,1); timings=errors;
        passes=zeros(count,1); completedErrors=errors;
        for index=1:count
            robustness=outcomes(index).Robustness;
            if isempty(robustness), continue; end
            passed(index)=robustness.ControllerIsRobust;
            errors(index)=robustness.(errorField);
            timings(index)=robustness.MaximumUpdateSeconds;
            passes(index)=sum(robustness.ScenarioPassed);
            finiteErrors=[];
            for scenario=1:numel(robustness.Runs)
                run=robustness.Runs{scenario};
                if ~isempty(run) && run.Completed && isfinite(run.(errorField))
                    finiteErrors(end+1)=run.(errorField); %#ok<AGROW>
                end
            end
            if ~isempty(finiteErrors), completedErrors(index)=max(finiteErrors); end
        end
        metrics=table(passed,errors,timings,passes,completedErrors, ...
            'VariableNames',{'Passed','Error','MaximumUpdateSeconds','PassedScenarios','CompletedError'});
        end
    end
end
