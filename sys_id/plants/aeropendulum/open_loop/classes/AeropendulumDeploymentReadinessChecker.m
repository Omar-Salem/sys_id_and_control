classdef AeropendulumDeploymentReadinessChecker
    methods (Static)
        function result = evaluate_candidates(result,cfg,identification,outputDirectory)
        if isempty(result.Candidates), return; end
        cfg.controller=result.Settings;
        outcomes=result.Candidates; finalists=result.FinalistIndices; p=result.Plant;
        outputPath=fullfile(outputDirectory,'controller_design.mat');

        robust={outcomes.Robustness}.';
        result.Robustness=robust;
        metrics=controller_design.robustness.ControllerResponseMetrics.scenarios(outcomes,'WorstSettledErrorRadians');
        passed=metrics.Passed; errors=metrics.Error; seconds=metrics.MaximumUpdateSeconds;
        scenarioPasses=metrics.PassedScenarios; completedErrors=metrics.CompletedError;
        generator=AeropendulumControllerCodeGenerator;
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
                        verification{index}.HostVerification=AeropendulumControllerCodeGenerator.verify( ...
                            implementation,verification{index}.Path,trace.ReferenceRadians, ...
                            trace.FilteredAngleRadians/p.Direction);
                        implementation.NumericalVerification=verification{index}.HostVerification;
                    end
                catch exception
                    verification{index}=struct('Generated',false,'Failure',string(exception.message));
                end
            end
            implementations{index}=implementation;
            readiness{index}=AeropendulumDeploymentReadinessChecker.run( ...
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
        genericRanking=renamevars(result.Ranking,'WorstCompletedScenarioErrorDegrees','WorstCompletedScenarioError');
        [genericRanking,order]=controller_design.ControllerCandidateSelection.deployment(genericRanking);
        result.Ranking=renamevars(genericRanking,'WorstCompletedScenarioError','WorstCompletedScenarioErrorDegrees');
        disp(result.Ranking);
        writetable(result.Ranking,fullfile(outputDirectory,'controller_ranking.csv'));
        available=finalists(~cellfun(@isempty,robust(finalists)));
        if isempty(available)
            result.Failure="No controller candidate completed tuning and robustness evaluation.";
            save(outputPath,'result','-v7.3');
            fprintf('Controller generation blocked: %s\n',result.Failure);
            return
        end
        orderedIndices=order(ismember(order,available));
        best=orderedIndices(1);
        result.SelectedController=outcomes(best).Candidate;
        result.ControllerIsRobust=passed(best);
        result.Implementation=implementations{best};
        result.VerificationCodegen=verification{best};
        result.DeploymentReadiness=readiness{best};
        result.ControllerIsDeploymentReady=ready(best);
        save(outputPath,'result','-v7.3');
        end

        function result = run(cfg,implementation,robustness,identification)
        s=cfg.controller; p=implementation.Plant;
        holds=identification.EquilibriumMap.Holds;
        stable=holds.AngleFromHangingDegrees(holds.Stable);
        maximumMeasured=NaN;
        if ~isempty(stable), maximumMeasured=max(stable); end
        coverage=~isempty(stable) && maximumMeasured>=s.maximumAngleDegrees;
        v=p.ActuatorSpanUs/p.CommandSpanUs;
        effective=max(0,v-p.NormalizedDeadband);
        authority=double(v>p.NormalizedDeadband)*(p.OnsetRatio+p.LinearRatio*effective+p.QuadraticRatio*effective^2);
        requiredAuthority=sin(p.MaximumAngle)*(1+s.holdingTorqueReserveFraction);
        holding=authority>=requiredAuthority;
        names=["measured equilibrium coverage";"horizontal holding reserve";"full reference range exercised"];
        passed=[coverage;holding; ...
            min(s.validationAnglesDegrees)<=0 && max(s.validationAnglesDegrees)>=s.maximumAngleDegrees];
        details=[string(sprintf('Stable measured coverage %.2f° (%.4f rad); requested %.2f° (%.4f rad)', ...
                maximumMeasured,deg2rad(maximumMeasured),s.maximumAngleDegrees,p.MaximumAngle)); ...
            string(sprintf('Maximum modeled torque / gravity torque %.4f; required %.4f with %.1f%% reserve', ...
                authority,requiredAuthority,100*s.holdingTorqueReserveFraction)); ...
            "Validation references must cover the entire requested range"];
        checks=table(names,passed,details,'VariableNames',{'Check','Passed','Detail'});
        result=controller_design.NonlinearControllerDeploymentReadinessChecker.run( ...
            implementation,robustness,s,cfg.closedLoopMCUProject.path,p.SampleTimeSeconds,checks);
        end
    end
end
