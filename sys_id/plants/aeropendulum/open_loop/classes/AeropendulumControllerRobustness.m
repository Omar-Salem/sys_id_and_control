classdef AeropendulumControllerRobustness
    methods (Static)
        function result = evaluate_candidates(result,modelFit,outputDirectory)
        if isempty(result.Candidates), return; end
        outcomes=result.Candidates; finalists=result.FinalistIndices;
        p=result.Plant; settings=result.Settings;
        signature=result.CheckpointSignature;
        robustnessSignature=struct('Search',signature,'Finalists',finalists);
        robustnessCheckpoint=execution.CandidateCheckpoint( ...
            fullfile(outputDirectory,'controller_robustness_checkpoint.mat'),robustnessSignature,numel(finalists));
        models=struct('FamilyFinalists',modelFit.FamilyFinalists);
        evaluate=@(position) AeropendulumControllerRobustness.run( ...
            outcomes(finalists(position)).Candidate,p,models,settings);
        failed=@(position,message) struct('Failure',string(message));
        jobs=execution.run_candidates(evaluate,failed,robustnessCheckpoint.Outcomes,true, ...
            settings.maximumCandidateSeconds,@(index,outcome) robustnessCheckpoint.completed(index,outcome));
        for position=1:numel(finalists)
            index=finalists(position);
            if ismember('Failure',fieldnames(jobs{position}))
                outcomes(index).Failure=jobs{position}.Failure;
            else
                outcomes(index).Robustness=jobs{position};
            end
        end
        result.Candidates=outcomes;
        result.Robustness={outcomes.Robustness}.';
        result.ControllerIsRobust=any(cellfun(@(r) ~isempty(r) && r.ControllerIsRobust,result.Robustness));
        result.FamilyFinalists=outcomes(finalists);
        result.ScenarioSummary=AeropendulumControllerRobustness.report(outcomes);
        disp(result.ScenarioSummary);
        writetable(result.ScenarioSummary,fullfile(outputDirectory,'controller_scenarios.csv'));

        save(fullfile(outputDirectory,'controller_design.mat'),'result','-v7.3');
        end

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
        requirements=struct('ErrorField','WorstSettledErrorRadians', ...
            'MinimumField','MinimumAngleRadians','MaximumField','MaximumAngleRadians', ...
            'MaximumSettledError',deg2rad(settings.maximumSettledErrorDegrees), ...
            'MinimumOutput',-p.MaximumOvershoot,'MaximumOutput',p.MaximumAngle+p.MaximumOvershoot);
        simulate=@(world,index) simulate_scenario(candidate,p,world,settings,index);
        result=controller_design.robustness.NonlinearControllerRobustnessChecker.run( ...
            worlds,simulate,requirements);
        end

        function summary = report(outcomes)
        metrics=struct('ErrorField','WorstSettledErrorRadians', ...
            'MinimumField','MinimumAngleRadians','MaximumField','MaximumAngleRadians', ...
            'ErrorColumn','WorstSettledErrorDegrees','MinimumColumn','MinimumAngleDegrees', ...
            'MaximumColumn','MaximumAngleDegrees','Scale',180/pi);
        summary=controller_design.robustness.NonlinearRobustnessReporter.report(outcomes,metrics);
        end
    end
end

function response = simulate_scenario(candidate,p,world,settings,index)
[simulation,readResponse,cleanup]=AeropendulumModelBuilder.build_model( ...
    candidate,p,world,settings,deg2rad(settings.validationAnglesDegrees),100+index); %#ok<ASGLU>
response=readResponse(sim(simulation));
end
