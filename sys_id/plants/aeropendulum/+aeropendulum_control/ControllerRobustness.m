classdef ControllerRobustness
    methods (Static)
        function result = run(candidate,p,modelFit,settings)
        worlds=struct('Name',"Nominal validation",'Plant',p,'Model',[], ...
            'InputBias',0,'LoadAcceleration',0);
        for scale=[-1 1]
            plant=p;
            plant.Gravity=p.Gravity*(1+scale*settings.parameterVariationFraction);
            plant.Damping=p.Damping*(1-scale*settings.parameterVariationFraction);
            plant.ActuatorTimeConstant=p.ActuatorTimeConstant*(1+scale*settings.parameterVariationFraction);
            worlds(end+1)=struct('Name',"Parameter stress "+scale,'Plant',plant,'Model',[], ...
                'InputBias',0,'LoadAcceleration',scale*settings.loadAccelerationRadPerSecondSquared); %#ok<AGROW>
        end
        delayed=p; delayed.DelayWhole=p.DelayWhole+1; delayed.DelayLength=p.DelayLength+1;
        delayed.DelaySeconds=p.DelaySeconds+p.SampleTimeSeconds;
        worlds(end+1)=struct('Name',"Additional command delay",'Plant',delayed,'Model',[], ...
            'InputBias',0,'LoadAcceleration',0);
        for row=modelFit.FamilyFinalists
            if isa(row.Model,'model_fitting.DelayedNonlinearModel'), continue; end
            worlds(end+1)=struct('Name',"Model family: "+row.Name,'Plant',p,'Model',row.Model, ...
                'InputBias',0,'LoadAcceleration',0); %#ok<AGROW>
        end
        runs=cell(numel(worlds),1); failures=strings(numel(worlds),1);
        passed=false(numel(worlds),1);
        for index=1:numel(worlds)
            try
                [simulation,readResponse,cleanup]=aeropendulum_control.build_model( ...
                    candidate,p,worlds(index),settings,deg2rad(settings.validationAnglesDegrees),100+index);
                run=readResponse(sim(simulation));
                runs{index}=run;
                passed(index)=run.Completed && run.SolverFailures==0 && ...
                    run.WorstSettledErrorRadians<=deg2rad(settings.maximumSettledErrorDegrees) && ...
                    run.MaximumAngleRadians<=p.MaximumAngle+p.MaximumOvershoot && ...
                    run.MinimumAngleRadians>=-p.MaximumOvershoot;
            catch exception
                failures(index)=string(exception.message);
            end
            clear cleanup
        end
        errors=cellfun(@error_value,runs);
        timings=cellfun(@timing_value,runs);
        result=struct('ControllerIsRobust',all(passed),'ScenarioPassed',passed, ...
            'ScenarioNames',string({worlds.Name}).','Runs',{runs},'Failures',failures, ...
            'WorstSettledErrorRadians',max(errors),'MaximumUpdateSeconds',max(timings), ...
            'EvidenceLevel',"Empirical nonlinear scenarios; no global stability certificate", ...
            'AnalyticalStabilityCertified',false);
        end

        function summary = report(outcomes)
        summary=table('Size',[0 9], ...
            'VariableTypes',{'string','string','logical','logical','double','double','double','double','string'}, ...
            'VariableNames',{'Candidate','Scenario','Completed','Passed','WorstSettledErrorDegrees', ...
            'MinimumAngleDegrees','MaximumAngleDegrees','SolverFailures','Failure'});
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
                    error=rad2deg(run.WorstSettledErrorRadians);
                    minimum=rad2deg(run.MinimumAngleRadians);
                    maximum=rad2deg(run.MaximumAngleRadians);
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

function value = error_value(run)
value=Inf;
if ~isempty(run), value=run.WorstSettledErrorRadians; end
end

function value = timing_value(run)
value=Inf;
if ~isempty(run), value=run.MaximumUpdateSeconds; end
end
