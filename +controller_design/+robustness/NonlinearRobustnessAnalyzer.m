classdef NonlinearRobustnessAnalyzer
    % Execute plant-supplied scenarios and retain failures as evidence.
    methods (Static)
        function result = run(scenarios,simulate)
        runs=cell(numel(scenarios),1);
        failures=strings(numel(scenarios),1);
        for index=1:numel(scenarios)
            try
                runs{index}=simulate(scenarios(index),index);
            catch exception
                failures(index)=string(exception.message);
            end
        end
        result=struct('ScenarioNames',string({scenarios.Name}).', ...
            'Runs',{runs},'Failures',failures, ...
            'EvidenceLevel',"Empirical nonlinear scenarios; no global stability certificate", ...
            'AnalyticalStabilityCertified',false);
        end
    end
end
