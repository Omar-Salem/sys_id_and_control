function result = design(cfg,modelFit,modelUncertainty,identification,outputDirectory)
if ~isfolder(outputDirectory), mkdir(outputDirectory); end
cfg.controller.targetBenchmarkPath=fullfile(outputDirectory,cfg.controller.targetBenchmarkFile);
result=struct('Status',"Blocked",'Candidates',[],'Ranking',table, ...
    'SelectedController',[],'ControllerIsRobust',false,'DeploymentReadiness',[], ...
    'ControllerIsDeploymentReady',false,'Implementation',[],'VerificationCodegen',[], ...
    'FirmwareCodegen',[],'Failure',"",'ModelUncertainty',modelUncertainty);
outputPath=fullfile(outputDirectory,'controller_design.mat');
rows=modelFit.FamilyFinalists;
eligible=find(string({rows.Family})=="equilibrium-idnlgrey");
if isempty(eligible)
    result.Failure="A fitted equilibrium-curve ODE is required for nonlinear controller prediction.";
    save(outputPath,'result','-v7.3');
    fprintf('Controller design blocked: %s\n',result.Failure);
    return
end
p=aeropendulum_control.ControllerTuner.plant_data(rows(eligible(1)).Model,cfg);
result.PredictionModelName=rows(eligible(1)).Name;
result.Plant=p;
result.Settings=cfg.controller;
fprintf('Controller design range: 0..%.1f ° (0..%.4f rad); period %.4f s.\n', ...
    cfg.controller.maximumAngleDegrees,p.MaximumAngle,p.SampleTimeSeconds);
candidates=aeropendulum_control.ControllerTuner.candidates(p,cfg.controller);
folder=fileparts(mfilename('fullpath'));
files=[dir(fullfile(folder,'*.m'));dir(which('aeropendulum_equilibrium_eom'));dir(which('aeropendulum_controller_step')); ...
    dir(which('aeropendulum_controller_block')); ...
    dir(which('controller_design.robustness.NonlinearRobustnessAnalyzer')); ...
    dir(which('controller_design.robustness.NonlinearControllerRobustnessChecker')); ...
    dir(which('controller_design.robustness.NonlinearRobustnessReporter')); ...
    dir(which('controller_design.NonlinearControllerDeploymentReadinessChecker')); ...
    dir(which('controller_design.codegen.MatlabControllerCodeGenerator')); ...
    dir(which('execution.run_candidates'));dir(which('execution.CandidateCheckpoint'))];
sources=cell(numel(files),2);
for index=1:numel(files)
    sourcePath=fullfile(files(index).folder,files(index).name);
    sources(index,:)={sourcePath,fileread(sourcePath)};
end
signature=struct('Plant',p,'Settings',cfg.controller, ...
    'Models',modelFit.FamilyFinalists,'Sources',{sources});
checkpoint=execution.CandidateCheckpoint(fullfile(outputDirectory,'controller_checkpoint.mat'), ...
    signature,numel(candidates));
completed=aeropendulum_control.ControllerTuner.run( ...
    candidates,p,cfg.controller,checkpoint);
outcomes=[completed{:}];
[result.TuningRanking,finalists]=aeropendulum_control.ControllerTuner.select(outcomes);
robustnessSignature=struct('Search',signature,'Finalists',finalists);
robustnessCheckpoint=execution.CandidateCheckpoint( ...
    fullfile(outputDirectory,'controller_robustness_checkpoint.mat'),robustnessSignature,numel(finalists));
models=struct('FamilyFinalists',modelFit.FamilyFinalists);
settings=cfg.controller;
evaluate=@(position) aeropendulum_control.ControllerRobustness.run( ...
    outcomes(finalists(position)).Candidate,p,models,settings);
failed=@(position,message) struct('Failure',string(message));
jobs=execution.run_candidates(evaluate,failed,robustnessCheckpoint.Outcomes,settings.useParallel, ...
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
result.FamilyFinalists=outcomes(finalists);
disp(result.TuningRanking);
writetable(result.TuningRanking,fullfile(outputDirectory,'controller_tuning.csv'));
result.ScenarioSummary=aeropendulum_control.ControllerRobustness.report(outcomes);
disp(result.ScenarioSummary);
writetable(result.ScenarioSummary,fullfile(outputDirectory,'controller_scenarios.csv'));

robust={outcomes.Robustness}.';
result.Robustness=robust;
passed=false(numel(outcomes),1); errors=inf(numel(outcomes),1); seconds=errors;
scenarioPasses=zeros(numel(outcomes),1); completedErrors=errors;
for index=1:numel(outcomes)
    if isempty(robust{index}), continue; end
    passed(index)=robust{index}.ControllerIsRobust;
    errors(index)=robust{index}.WorstSettledErrorRadians;
    seconds(index)=robust{index}.MaximumUpdateSeconds;
    scenarioPasses(index)=sum(robust{index}.ScenarioPassed);
    runs=robust{index}.Runs;
    finiteErrors=cellfun(@completed_error,runs);
    if any(isfinite(finiteErrors)), completedErrors(index)=max(finiteErrors(isfinite(finiteErrors))); end
end
generator=aeropendulum_control.ControllerCodeGenerator;
implementations=cell(numel(outcomes),1); readiness=implementations; verification=implementations;
ready=false(numel(outcomes),1); generated=ready;
for index=reshape(finalists,1,[])
    if isempty(robust{index}), continue; end
    implementation=generator.prepare_controller_data(outcomes(index).Candidate,p);
    if cfg.controller.generateVerificationCode
        try
            verification{index}=generator.build_verification(implementation, ...
                fullfile(outputDirectory,sprintf('candidate_%02d_verification',index)));
            if ~isempty(outcomes(index).Tuning)
                trace=outcomes(index).Tuning;
                verification{index}.HostVerification=aeropendulum_control.ControllerCodeGenerator.verify( ...
                    implementation,verification{index}.Path,trace.ReferenceRadians, ...
                    trace.FilteredAngleRadians/p.Direction);
                implementation.NumericalVerification=verification{index}.HostVerification;
            end
        catch exception
            verification{index}=struct('Generated',false,'Failure',string(exception.message));
        end
    end
    implementations{index}=implementation;
    readiness{index}=aeropendulum_control.DeploymentReadinessChecker.run( ...
        cfg,implementation,robust{index},identification);
    ready(index)=readiness{index}.ControllerIsDeploymentReady;
    generated(index)=~isempty(verification{index}) && verification{index}.Generated;
end
result.DeploymentChecks=readiness;
result.VerificationArtifacts=verification;
names=string(arrayfun(@(o) o.Candidate.Name,outcomes,'UniformOutput',false)).';
familyFinalist=ismember((1:numel(outcomes)).',finalists);
result.Ranking=table(names,passed,ready,errors,rad2deg(errors),seconds,scenarioPasses,rad2deg(completedErrors),generated,familyFinalist, ...
    'VariableNames',{'Candidate','ScenarioRobustnessPassed','DeploymentReady', ...
    'WorstSettledErrorRadians','WorstSettledErrorDegrees','MaximumHostUpdateSeconds', ...
    'PassedScenarios','WorstCompletedScenarioErrorDegrees','VerificationCodeGenerated','FamilyFinalist'});
result.Ranking=sortrows(result.Ranking, ...
    {'FamilyFinalist','DeploymentReady','ScenarioRobustnessPassed','VerificationCodeGenerated','PassedScenarios','WorstCompletedScenarioErrorDegrees','MaximumHostUpdateSeconds'}, ...
    {'descend','descend','descend','descend','descend','ascend','ascend'});
disp(result.Ranking);
writetable(result.Ranking,fullfile(outputDirectory,'controller_ranking.csv'));
available=finalists(~cellfun(@isempty,robust(finalists)));
if isempty(available)
    result.Failure="No controller candidate completed tuning and robustness evaluation.";
    save(outputPath,'result','-v7.3');
    fprintf('Controller generation blocked: %s\n',result.Failure);
    return
end
[~,order]=sortrows([~ready(available),~passed(available),~generated(available),-scenarioPasses(available),completedErrors(available),seconds(available)],[1 2 3 4 5 6]);
best=available(order(1));
result.SelectedController=outcomes(best).Candidate;
result.ControllerIsRobust=passed(best);
result.Implementation=implementations{best};
result.VerificationCodegen=verification{best};
result.DeploymentReadiness=readiness{best};
result.ControllerIsDeploymentReady=ready(best);
implementation=implementations{best};
if result.ControllerIsDeploymentReady
    try
        result.FirmwareCodegen=generator.run(cfg,implementation,result.DeploymentReadiness);
        result.Status="Generated";
    catch exception
        result.Status="Generation failed";
        result.ControllerIsDeploymentReady=false;
        result.Failure=string(exception.message);
    end
else
    result.Status="Deployment blocked";
    if ismember('NumericalVerification',fieldnames(implementation)) && implementation.NumericalVerification.Passed
        result.FirmwareCodegen=generator.stage_verification(cfg,implementation);
        result.Status="Generated for verification";
        fprintf('Controller C generated for verification; actuator enable remains disabled.\n');
    end
    fprintf('Deployment blocked; controller evidence saved to %s.\n',outputPath);
end
save(outputPath,'result','-v7.3');
end

function value = completed_error(run)
value=Inf;
if ~isempty(run) && run.Completed, value=run.WorstSettledErrorRadians; end
end
