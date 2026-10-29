classdef ControllerTuner
    methods (Static)
        function outcomes = run(candidates,p,settings,checkpoint)
        evaluate=@(index) aeropendulum_control.ControllerTuner.evaluate(candidates(index),p,settings);
        failed=@(index,message) struct('Candidate',candidates(index),'Tuning',[], ...
            'Robustness',[],'Failure',string(message),'ElapsedSeconds',settings.maximumCandidateSeconds);
        outcomes=execution.run_candidates(evaluate,failed,checkpoint.Outcomes, ...
            settings.useParallel,settings.maximumCandidateSeconds,@(index,outcome) checkpoint.completed(index,outcome));
        end

        function [ranking,finalists] = select(outcomes)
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
            completed(index)=tuning.Completed && isfinite(tuning.WorstSettledErrorRadians);
            if completed(index)
                worst(index)=tuning.WorstSettledErrorRadians;
                meanError(index)=tuning.MeanShapedTrackingErrorRadians;
            end
        end
        ranking=table((1:count).',names,families,completed,worst,rad2deg(worst),meanError, ...
            'VariableNames',{'CandidateIndex','Candidate','Family','Completed', ...
            'WorstDevelopmentErrorRadians','WorstDevelopmentErrorDegrees','MeanShapedErrorRadians'});
        ranking=sortrows(ranking,{'Completed','WorstDevelopmentErrorRadians','MeanShapedErrorRadians','CandidateIndex'}, ...
            {'descend','ascend','ascend','ascend'});
        eligible=ranking(ranking.Completed,:);
        [~,first]=unique(eligible.Family,'stable');
        finalists=eligible.CandidateIndex(first);
        ranking.FamilyFinalist=ismember(ranking.CandidateIndex,finalists);
        end

        function outcome = evaluate(candidate,p,settings)
        started=tic;
        outcome=struct('Candidate',candidate,'Tuning',[],'Robustness',[],'Failure',candidate.Failure,'ElapsedSeconds',0);
        if candidate.Available
            try
                world=struct('Name',"Nominal development",'Plant',p,'Model',[], ...
                    'InputBias',0,'LoadAcceleration',0);
                [simulation,readResponse,cleanup]=aeropendulum_control.build_model( ...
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
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        s=cfg.controller;
        ts=s.sampleTimeSeconds;
        validateattributes(ts,{'numeric'},{'scalar','finite','positive'});
        assert(abs(sensorSampleTime-1/cfg.mcu.sampleRateHz)<1e-12, ...
            'ControllerDesign:AcquisitionSampleTime','Saved model and configured sensor sample clocks must match.');
        ratio=delay/ts; whole=floor(ratio); fraction=ratio-whole;
        if fraction<1e-10, fraction=0; end
        p=struct('Gravity',values(1),'Damping',values(2),'OnsetRatio',values(3), ...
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
        model.Model.ParameterLength=13;
        model.Model.StateFcn=@aeropendulum_control.Controller.mpc_state_rate;
        for stage=1:spec.PredictionHorizon+1
            model.Stages(stage).CostFcn=@aeropendulum_control.Controller.mpc_cost;
            model.Stages(stage).CostJacFcn=@aeropendulum_control.Controller.mpc_cost_jacobian;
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
        parameters=[p.Gravity;p.Damping;p.OnsetRatio;p.LinearRatio;p.QuadraticRatio; ...
            p.ActuatorTimeConstant;p.NormalizedDeadband;p.CommandSpanUs;p.ActuatorSpanUs; ...
            p.SampleTimeSeconds;p.SensorSampleTimeSeconds;p.DelayWhole;p.DelayFraction];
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
                spec=aeropendulum_control.ControllerTuner.prepare_mpc(p,spec);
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
