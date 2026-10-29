classdef ControllerCandidateSelection
    methods (Static)
        function [ranking,finalists] = select(outcomes,errorField,meanField)
        % Tune on development data only. Robustness/deployment results cannot
        % promote a different parameter set within a controller family.
        count=numel(outcomes);
        names=strings(count,1); families=names; completed=false(count,1);
        worst=inf(count,1); meanError=worst;
        for index=1:count
            names(index)=outcomes(index).Candidate.Name;
            families(index)=outcomes(index).Candidate.Family;
            tuning=outcomes(index).Tuning;
            if isempty(tuning), continue; end
            completed(index)=tuning.Completed && isfinite(tuning.(errorField));
            if completed(index)
                worst(index)=tuning.(errorField);
                meanError(index)=tuning.(meanField);
            end
        end
        ranking=table((1:count).',names,families,completed,worst,meanError, ...
            'VariableNames',{'CandidateIndex','Candidate','Family','Completed', ...
            'WorstDevelopmentError','MeanShapedError'});
        ranking=sortrows(ranking,{'Completed','WorstDevelopmentError','MeanShapedError','CandidateIndex'}, ...
            {'descend','ascend','ascend','ascend'});
        eligible=ranking(ranking.Completed,:);
        [~,first]=unique(eligible.Family,'stable');
        finalists=eligible.CandidateIndex(first);
        ranking.FamilyFinalist=ismember(ranking.CandidateIndex,finalists);
        end

        function [ranking,order] = deployment(ranking)
        [ranking,order]=sortrows(ranking, ...
            {'FamilyFinalist','DeploymentReady','ScenarioRobustnessPassed','VerificationCodeGenerated','PassedScenarios','WorstCompletedScenarioError','MaximumHostUpdateSeconds'}, ...
            {'descend','descend','descend','descend','descend','ascend','ascend'});
        end
    end
end
