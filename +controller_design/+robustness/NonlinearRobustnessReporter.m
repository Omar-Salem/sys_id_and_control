classdef NonlinearRobustnessReporter
    methods (Static)
        function summary = report(outcomes,metrics)
        summary=table('Size',[0 9], ...
            'VariableTypes',{'string','string','logical','logical','double','double','double','double','string'}, ...
            'VariableNames',{'Candidate','Scenario','Completed','Passed',metrics.ErrorColumn, ...
            metrics.MinimumColumn,metrics.MaximumColumn,'SolverFailures','Failure'});
        for candidateIndex=1:numel(outcomes)
            outcome=outcomes(candidateIndex);
            if isempty(outcome.Robustness)
                summary(end+1,:)={outcome.Candidate.Name,"Candidate evaluation",false,false,Inf,NaN,NaN,NaN,outcome.Failure};
                continue
            end
            robustness=outcome.Robustness;
            for scenarioIndex=1:numel(robustness.Runs)
                run=robustness.Runs{scenarioIndex};
                failure=robustness.Failures(scenarioIndex);
                completed=false; error=Inf; minimum=NaN; maximum=NaN; solverFailures=NaN;
                if ~isempty(run)
                    completed=run.Completed;
                    error=metrics.Scale*run.(metrics.ErrorField);
                    minimum=metrics.Scale*run.(metrics.MinimumField);
                    maximum=metrics.Scale*run.(metrics.MaximumField);
                    solverFailures=run.SolverFailures;
                    if ~completed && strlength(failure)==0
                        if ismember('Failure',fieldnames(run))
                            failure=run.Failure;
                        else
                            failure="Simulation stopped before all references completed";
                        end
                    end
                end
                summary(end+1,:)={outcome.Candidate.Name,robustness.ScenarioNames(scenarioIndex), ...
                    completed,robustness.ScenarioPassed(scenarioIndex),error,minimum,maximum,solverFailures,failure};
            end
        end
        end
    end
end
