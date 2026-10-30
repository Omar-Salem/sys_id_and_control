classdef AeropendulumControllerTuner
    methods (Static)
        function result = tune(cfg,modelFit,modelUncertainty,systemDynamics,outputDirectory)
        if ~isfolder(outputDirectory), mkdir(outputDirectory); end
        cfg.controller=AeropendulumControllerTuner.measured_settings(cfg.controller,systemDynamics);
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
        p=AeropendulumControllerTuner.plant_data(rows(eligible(1)).Model,cfg);
        result.PredictionModelName=rows(eligible(1)).Name;
        result.Plant=p;
        result.Settings=cfg.controller;
        result.MeasuredDynamics=systemDynamics;
        fprintf('Controller design range: 0..%.1f° (0..%.4f rad); period %.4f s.\n', ...
            cfg.controller.maximumAngleDegrees,p.MaximumAngle,p.SampleTimeSeconds);
        candidates=AeropendulumControllerTuner.candidates(p,cfg.controller);
        folder=fileparts(mfilename('fullpath'));
        files=[dir(fullfile(folder,'*.m'));dir(which('aeropendulum_equilibrium_eom'));dir(which('aeropendulum_controller_step')); ...
            dir(which('aeropendulum_controller_block')); ...
            dir(which('controller_design.robustness.NonlinearRobustnessAnalyzer')); ...
            dir(which('controller_design.robustness.NonlinearControllerRobustnessChecker')); ...
            dir(which('controller_design.robustness.NonlinearRobustnessReporter')); ...
            dir(which('controller_design.NonlinearControllerDeploymentReadinessChecker')); ...
            dir(which('controller_design.codegen.MatlabControllerCodeGenerator')); ...
            dir(which('controller_design.ReferenceGovernor')); ...
            dir(which('controller_design.ControllerCandidateSelection')); ...
            dir(which('controller_design.robustness.ControllerResponseMetrics')); ...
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
        completed=AeropendulumControllerTuner.run( ...
            candidates,p,cfg.controller,checkpoint);
        outcomes=[completed{:}];
        [result.TuningRanking,finalists]=AeropendulumControllerTuner.select(outcomes);
        result.Candidates=outcomes;
        result.FinalistIndices=finalists;
        result.CheckpointSignature=signature;
        disp(result.TuningRanking);
        writetable(result.TuningRanking,fullfile(outputDirectory,'controller_tuning.csv'));
        save(outputPath,'result','-v7.3');
        end

        function settings = measured_settings(settings,dynamics)
        % Dimensional settings come from the filtered-output step fit.
        ts=settings.sampleTimeSeconds;
        bandwidth=2*pi*dynamics.BandwidthHz;
        delay=dynamics.InputDelay;
        settling=dynamics.SettlingTime;
        noise=dynamics.FitQuality.BaselineNoiseSigma;
        validateattributes(ts,{'numeric'},{'scalar','positive','finite'});
        validateattributes(bandwidth,{'numeric'},{'scalar','positive','finite'});
        validateattributes(settling,{'numeric'},{'scalar','positive','finite'});
        validateattributes(delay,{'numeric'},{'scalar','nonnegative','finite'});
        validateattributes(noise,{'numeric'},{'scalar','nonnegative','finite'});
        validateattributes(settings.inverseBandwidthFactors,{'numeric'},{'vector','positive','finite'});
        validateattributes(settings.predictionHorizonSettlingFractions,{'numeric'},{'vector','positive','finite'});
        validateattributes(settings.referenceRateDegreesPerSecond,{'numeric'},{'scalar','positive','finite'});
        validateattributes(settings.referenceAccelerationDegreesPerSecondSquared,{'numeric'},{'scalar','positive','finite'});
        settings.measurementNoiseRadians=noise;
        % Search below the measured bandwidth, delay and sampled-time scales.
        ceiling=min(bandwidth,1/(delay+ts));
        settings.inverseBandwidthsRadPerSecond=unique(min( ...
            ceiling,bandwidth*reshape(settings.inverseBandwidthFactors,1,[])));
        settings.predictionHorizons=unique(max(2,ceil((delay+ ...
            settling*reshape(settings.predictionHorizonSettlingFractions,1,[]))/ts)));
        trajectories={settings.developmentAnglesDegrees,settings.validationAnglesDegrees};
        largestStep=0;
        for index=1:numel(trajectories)
            largestStep=max(largestStep,max(abs(diff([0;trajectories{index}(:)]))));
        end
        travel=largestStep/settings.referenceRateDegreesPerSecond + ...
            settings.referenceRateDegreesPerSecond/settings.referenceAccelerationDegreesPerSecondSquared;
        settings.holdSeconds=ceil((travel+settling+delay)/ts)*ts;
        end

        function outcomes = run(candidates,p,settings,checkpoint)
        evaluate=@(index) AeropendulumControllerTuner.evaluate(candidates(index),p,settings);
        failed=@(index,message) struct('Candidate',candidates(index),'Tuning',[], ...
            'Robustness',[],'Failure',string(message),'ElapsedSeconds',settings.maximumCandidateSeconds);
        outcomes=execution.run_candidates(evaluate,failed,checkpoint.Outcomes, ...
            true,settings.maximumCandidateSeconds,@(index,outcome) checkpoint.completed(index,outcome));
        end

        function [ranking,finalists] = select(outcomes)
        [ranking,finalists]=controller_design.ControllerCandidateSelection.select( ...
            outcomes,'WorstSettledErrorRadians','MeanShapedTrackingErrorRadians');
        ranking=renamevars(ranking,{'WorstDevelopmentError','MeanShapedError'}, ...
            {'WorstDevelopmentErrorRadians','MeanShapedErrorRadians'});
        ranking.WorstDevelopmentErrorDegrees=rad2deg(ranking.WorstDevelopmentErrorRadians);
        ranking=movevars(ranking,'WorstDevelopmentErrorDegrees','After','WorstDevelopmentErrorRadians');
        end

        function outcome = evaluate(candidate,p,settings)
        started=tic;
        outcome=struct('Candidate',candidate,'Tuning',[],'Robustness',[],'Failure',candidate.Failure,'ElapsedSeconds',0);
        if candidate.Available
            try
                world=struct('Name',"Nominal development",'Plant',p,'Model',[], ...
                    'InputBias',0,'LoadAcceleration',0);
                [simulation,readResponse,cleanup]=AeropendulumModelBuilder.build_model( ...
                    candidate,p,world,settings,deg2rad(settings.developmentAnglesDegrees),1);
                outcome.Tuning=readResponse(sim(simulation));
                if ~outcome.Tuning.Completed
                    outcome.Failure="Development trajectory failed: "+outcome.Tuning.Failure;
                end
            catch exception
                outcome.Failure=string(exception.message);
            end
        end
        outcome.ElapsedSeconds=toc(started);
        end
        function p = plant_data(model,cfg)
        if isa(model,'model_fitting.DelayedNonlinearModel')
            delay=model.InputDelay; sensorSampleTime=model.SampleTimeSeconds; model=model.Plant;
        else
            error('ControllerDesign:MissingTransportDelay','A delayed equilibrium ODE is required for controller design.');
        end
        assert(isa(model,'idnlgrey') && strcmp(model.FileName,'aeropendulum_equilibrium_eom'), ...
            'ControllerDesign:PredictionModel','Expected the equilibrium-curve ODE.');
        values=[model.Parameters.Value]; data=model.FileArgument{1};
        friction=values(7:8); speedScale=data.FrictionSpeedScale;
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        s=cfg.controller;
        ts=s.sampleTimeSeconds;
        validateattributes(ts,{'numeric'},{'scalar','finite','positive'});
        assert(abs(sensorSampleTime-1/cfg.mcu.sampleRateHz)<1e-12, ...
            'ControllerDesign:AcquisitionSampleTime','Saved model and configured sensor sample clocks must match.');
        ratio=delay/ts; whole=floor(ratio); fraction=ratio-whole;
        if fraction<1e-10, fraction=0; end
        p=struct('Coulomb',friction(1),'QuadraticDrag',friction(2),'FrictionSpeedScale',speedScale, ...
            'Gravity',values(1),'Damping',values(2),'OnsetRatio',values(3), ...
            'LinearRatio',values(4),'QuadraticRatio',values(5),'ActuatorTimeConstant',values(6), ...
            'NormalizedDeadband',data.NormalizedDeadband,'CommandSpanUs',data.CommandSpanUs, ...
            'Direction',data.Direction,'ActuatorLowerUs',limits(1),'ActuatorSpanUs',diff(limits), ...
            'SampleTimeSeconds',ts,'SensorSampleTimeSeconds',1/cfg.mcu.sampleRateHz, ...
            'DelaySeconds',delay,'DelayWhole',whole,'DelayFraction',fraction, ...
            'DelayLength',max(1,whole+double(fraction>0)), ...
            'MaximumAngle',deg2rad(s.maximumAngleDegrees),'MaximumOvershoot',deg2rad(s.maximumOvershootDegrees), ...
            'MaximumCommandChange',s.maximumCommandRatePerSecond*ts, ...
            'ReferenceRate',deg2rad(s.referenceRateDegreesPerSecond), ...
            'ReferenceAcceleration',deg2rad(s.referenceAccelerationDegreesPerSecondSquared), ...
            'MeasurementVariance',s.measurementNoiseRadians^2,'ProcessNoise',[1e-8;1e-5;1e-3;1e-4]);
        validateattributes(values,{'numeric'},{'finite','nonnegative'});
        validateattributes(p.ActuatorTimeConstant,{'numeric'},{'positive'});
        validateattributes(p.Gravity,{'numeric'},{'positive'});
        assert(p.MaximumCommandChange*p.ActuatorSpanUs>=1,'ControllerDesign:CommandResolution', ...
            'The rate limit must allow at least one ESC command quantum per controller update.');
        assert(abs(ts/p.SensorSampleTimeSeconds-round(ts/p.SensorSampleTimeSeconds))<1e-9, ...
            'ControllerDesign:SampleTime','Controller period must be an integer number of sensor periods.');
        end

        function spec = prepare_mpc(p,spec)
        spec.SimulationSolver='';
        model=nlmpcMultistage(spec.PredictionHorizon,4+p.DelayLength,1);
        model.Ts=p.SampleTimeSeconds;
        model.UseMVRate=true;
        model.Model.IsContinuousTime=true;
        model.Model.ParameterLength=16;
        model.Model.StateFcn=@AeropendulumController.mpc_state_rate;
        for stage=1:spec.PredictionHorizon+1
            model.Stages(stage).CostFcn=@AeropendulumController.mpc_cost;
            model.Stages(stage).CostJacFcn=@AeropendulumController.mpc_cost_jacobian;
            model.Stages(stage).ParameterLength=5;
        end
        model.MV.Min=0; model.MV.Max=1;
        model.MV.RateMin=-spec.MaximumCommandChange;
        model.MV.RateMax=spec.MaximumCommandChange;
        model.Optimization.Solver="cgmres";
        model.Optimization.SolverOptions.ShootingMethod="single-shooting";
        model.Optimization.SolverOptions.MaxIterations=spec.MaximumIterations;
        model.Optimization.SolverOptions.Restart=0;
        model.Optimization.SolverOptions.FiniteDifferenceStepSize=1e-5;
        friction=[p.Coulomb;p.QuadraticDrag;p.FrictionSpeedScale];
        parameters=[p.Gravity;p.Damping;p.OnsetRatio;p.LinearRatio;p.QuadraticRatio; ...
            p.ActuatorTimeConstant;p.NormalizedDeadband;p.CommandSpanUs;p.ActuatorSpanUs; ...
            p.SampleTimeSeconds;p.SensorSampleTimeSeconds;p.DelayWhole;p.DelayFraction;friction];
        stageParameters=repmat([0;0;0;p.MaximumAngle;100],spec.PredictionHorizon+1,1);
        stageParameters(end)=200;
        [spec.CoreData,spec.InitialOnlineData]=getCodeGenerationData(model, ...
            zeros(4+p.DelayLength,1),0,StateFcnParameter=parameters,StageParameter=stageParameters);
        end

        function candidates = candidates(p,settings)
        candidates=struct('Name',{},'Family',{},'Specification',{},'Available',{},'Failure',{});
        for bandwidth=reshape(settings.inverseBandwidthsRadPerSecond,1,[])
            for integralFactor=reshape(settings.inverseIntegralGainFactors,1,[])
                spec=struct('Bandwidth',bandwidth,'DampingRatio',1, ...
                    'IntegralGain',integralFactor*bandwidth^3,'MaximumIntegral',2,'LagCompensation',.5);
                candidates(end+1)=struct('Name',"Inverse dynamics bandwidth "+bandwidth+" integral factor "+integralFactor, ...
                    'Family',"inverse-dynamics",'Specification',spec, ...
                    'Available',true,'Failure',""); %#ok<AGROW>
            end
        end
        for horizon=reshape(settings.predictionHorizons,1,[])
            spec=struct('PredictionHorizon',horizon, ...
                'MaximumIterations',settings.maximumSolverIterations, ...
                'MaximumCommandChange',settings.maximumCommandRatePerSecond*p.SampleTimeSeconds);
            available=~isempty(which('nlmpcMultistage')) && license('test','MPC_Toolbox');
            failure="";
            if available
                spec=AeropendulumControllerTuner.prepare_mpc(p,spec);
            else
                failure="Model Predictive Control Toolbox is required for C/GMRES nonlinear MPC.";
            end
            candidates(end+1)=struct('Name',"C/GMRES nonlinear MPC horizon "+horizon,'Family',"nmpc", ...
                'Specification',spec, ...
                'Available',available,'Failure',failure); %#ok<AGROW>
        end
        end
    end
end
