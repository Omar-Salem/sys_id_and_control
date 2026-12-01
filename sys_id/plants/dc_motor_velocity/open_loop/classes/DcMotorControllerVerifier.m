classdef DcMotorControllerVerifier
    % Recorded-signal verification of the actual firmware control composition.
    properties (Access=private)
        Policy
        Config
        Deadzone
        Identification
    end
    methods
        function obj = DcMotorControllerVerifier(policy,cfg,deadzone,identification)
        obj.Policy=policy; obj.Config=cfg; obj.Deadzone=deadzone; obj.Identification=identification;
        end
        function report = run(obj,data,folder,limits,settings,saveEvidence)
        trials=obj.trials(data,limits,settings);
        report=controller_design.codegen.PIDGeneratedCodeVerifier.run(data,folder,limits,settings,trials);
        common=fullfile(fileparts(which('setup_sys_id_paths')),'firmware','plants','dc_motor_velocity');
        source=fullfile(fileparts(mfilename('fullpath')),'MotorControllerReplay.cpp');
        runtime=fullfile(common,'dc_motor_velocity_closed_loop','src');
        sources=dir(fullfile(folder,'*.c'));
        paths=fullfile(string({sources.folder}),string({sources.name}));
        mex('-R2018a','-silent','-c','-outdir',folder,['-I' char(folder)],paths{:});
        objects=dir(fullfile(folder,'*.o'));
        objectPaths=fullfile(string({objects.folder}),string({objects.name}));
        parameters=obj.Policy.friction_parameters(obj.Config,obj.Deadzone);
        macroNames=["DC_MOTOR_FORWARD_BREAKAWAY_PWM","DC_MOTOR_FORWARD_COULOMB_PWM", ...
            "DC_MOTOR_REVERSE_BREAKAWAY_PWM","DC_MOTOR_REVERSE_COULOMB_PWM", ...
            "DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC", ...
            "DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC", ...
            "DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC"];
        calibrationDefines=compose('-D%s=%.9g',macroNames(:),parameters(1:numel(macroNames)).');
        name='motor_controller_replay';
        window=obj.Deadzone.Timing.MeasureSampleCount;
        mex('-R2018a','-silent','-outdir',folder,'-output',name, ...
            ['-I' char(folder)],['-I' runtime],['-I' fullfile(common,'dc_motor_velocity_common','src')], ...
            sprintf('-DPOSITION_CONTROL=%d',obj.Policy.position_control()), ...
            sprintf('-DMOTION_WINDOW_SAMPLES=%d',window), ...
            sprintf('-DSAMPLE_TIME_SECONDS=%sf',controller_design.codegen.PIDControllerImplementation.sample_time_text(data)), ...
            sprintf('-DDC_MOTOR_ACTUATOR_1_INPUT_LOWER_LIMIT=%.9g',limits(1)), ...
            sprintf('-DDC_MOTOR_ACTUATOR_1_INPUT_UPPER_LIMIT=%.9g',limits(2)), ...
            sprintf('-DDC_MOTOR_OUTPUT_1_ENCODER_COUNTS_PER_REVOLUTION=%d',obj.Config.outputs(1).encoder.countsPerRevolution), ...
            calibrationDefines{:},source,fullfile(runtime,'GeneratedController.cpp'),objectPaths{:});
        addpath(folder);
        cleanup=onCleanup(@() controller_design.codegen.PIDGeneratedCodeVerifier.unload(folder,name));
        checks=struct('PidMatchesSimulink',true,'CompensationMatchesReference',true, ...
            'CommandMatchesReference',true,'FilteredMotionMatches',true, ...
            'EnableResetStateMatches',true,'FiniteAndBounded',true,'IntegerDutyAndDirection',true, ...
            'StoppedOutputZero',true,'StopBeforeApplyZero',true);
        coverage=struct('PositiveLimiting',false,'NegativeLimiting',false, ...
            'CompensationExercised',false,'Stopped',false,'StopBeforeApply',false, ...
            'ReenabledWithReset',false,'ExplicitReset',false,'ZeroReference',false);
        if obj.Policy.position_control(), coverage.ZeroPositionRemainsEnabled=false; else, coverage.ZeroVelocityDisables=false; end
        outputs=cell(numel(report.Trials),1);
        tolerance=settings.absoluteToleranceOutputSpanFraction*diff(limits);
        for index=1:numel(report.Trials)
            trial=report.Trials(index);
            actual=motor_controller_replay(trial.Inputs(:,1:2),trial.TimestampUs,trial.Events);
            expected=obj.reference(trial,parameters,limits);
            pid=controller_design.codegen.PIDGeneratedCodeVerifier.compare(trial.Expected,actual(:,1),limits,settings);
            command=controller_design.codegen.PIDGeneratedCodeVerifier.compare(expected.Command,actual(:,3),limits,settings);
            checks.PidMatchesSimulink=checks.PidMatchesSimulink && pid.Passed;
            checks.CommandMatchesReference=checks.CommandMatchesReference && command.Passed;
            errorLimit=tolerance+settings.relativeTolerance*abs(expected.Compensated);
            checks.CompensationMatchesReference=checks.CompensationMatchesReference && all(abs(double(actual(:,2))-double(expected.Compensated))<=errorLimit);
            motionLimit=obj.Policy.motion_tolerance(obj.Config,trial.Inputs(:,2),expected.Motion);
            checks.FilteredMotionMatches=checks.FilteredMotionMatches && all(abs(double(actual(:,6))-double(expected.Motion))<=motionLimit);
            checks.EnableResetStateMatches=checks.EnableResetStateMatches && isequal(logical(actual(:,7)),trial.Enabled) && isequal(logical(actual(:,8)),trial.Reset);
            checks.FiniteAndBounded=checks.FiniteAndBounded && all(isfinite(actual),'all') && all(actual(:,9)==1) && all(actual(:,3)>=limits(1) & actual(:,3)<=limits(2));
            checks.IntegerDutyAndDirection=checks.IntegerDutyAndDirection && all(actual(:,4)==floor(abs(actual(:,3)))) && all(actual(:,5)==sign(actual(:,3)));
            stopped=~trial.Enabled;
            race=trial.Events(:,3);
            checks.StoppedOutputZero=checks.StoppedOutputZero && all(actual(stopped,3:5)==0,'all');
            checks.StopBeforeApplyZero=checks.StopBeforeApplyZero && all(actual(race,3:5)==0,'all');
            coverage.PositiveLimiting=coverage.PositiveLimiting || any(abs(actual(:,3)-limits(2))<=tolerance);
            coverage.NegativeLimiting=coverage.NegativeLimiting || any(abs(actual(:,3)-limits(1))<=tolerance);
            coverage.CompensationExercised=coverage.CompensationExercised || any(abs(actual(:,2)-actual(:,1))>tolerance);
            coverage.Stopped=coverage.Stopped || any(stopped);
            coverage.StopBeforeApply=coverage.StopBeforeApply || any(race & abs(actual(:,1))>tolerance);
            coverage.ReenabledWithReset=coverage.ReenabledWithReset || any(trial.Enabled & [false;~trial.Enabled(1:end-1)] & trial.Reset);
            coverage.ExplicitReset=coverage.ExplicitReset || any(trial.Events(:,1) & trial.Events(:,2) & trial.Reset);
            zero=trial.Inputs(:,1)==0;
            coverage.ZeroReference=coverage.ZeroReference || any(zero);
            if obj.Policy.position_control()
                coverage.ZeroPositionRemainsEnabled=coverage.ZeroPositionRemainsEnabled || any(zero & trial.Enabled);
            else
                coverage.ZeroVelocityDisables=coverage.ZeroVelocityDisables || any(zero & ~trial.Enabled);
            end
            outputs{index}=struct('Actual',actual,'Expected',expected);
        end
        sourceFiles={fullfile(runtime,'GeneratedController.cpp'),fullfile(runtime,'GeneratedController.h'), ...
            fullfile(common,'dc_motor_velocity_common','src','MotorControlRuntime.h'), ...
            fullfile(common,'dc_motor_velocity_common','src','MotorFrictionCompensation.h'), ...
            fullfile(common,'dc_motor_velocity_common','src','Actuator.h')};
        verifiedSources=cellfun(@(path) struct('Path',string(path),'Contents',string(fileread(path))),sourceFiles);
        report.Composed=struct('Sources',{verifiedSources},'FrictionParameters',parameters, ...
            'MotionWindowSamples',window,'PositionControl',obj.Policy.position_control(), ...
            'ActuatorLimits',limits,'ControllerSampleTimeSeconds',data.sampleTimeSeconds,'Passed',all(structfun(@(x)x,checks)) && all(structfun(@(x)x,coverage)), ...
            'Checks',checks,'Coverage',coverage,'Trials',{outputs}, ...
            'Scope',"Actual generated PID, friction, enable/reset state, final stop interlock and integer PWM conversion; recorded measurements with imposed host commands. This does not qualify closed-loop hardware or ESP32 scheduling.");
        report.Passed=report.Passed && report.Composed.Passed;
        save(fullfile(folder,'controller_verification.mat'),'report');
        saveEvidence(struct('controllerVerification',report));
        assert(report.Passed,'ControllerVerification:ComposedFailed', ...
            'Composed motor controller replay failed. See controller_verification.mat and the retained controllerVerification report.');
        fprintf('Composed firmware controller verification PASSED on recorded filtered measurements.\n');
        end

    end
    methods (Access=private)
        function trials = trials(obj,data,limits,settings)
        validateattributes(limits,{'numeric'},{'vector','numel',2,'finite'});
        assert(limits(1)<=0 && limits(2)>=0 && limits(1)<limits(2),'ControllerVerification:ActuatorLimits', ...
            'Motor verification requires zero and a nonzero command in the configured range.');
        validateattributes(settings.phaseDurationSeconds,{'numeric'},{'scalar','finite','positive'});
        validateattributes(settings.relativeTolerance,{'numeric'},{'scalar','finite','positive'});
        validateattributes(settings.absoluteToleranceOutputSpanFraction,{'numeric'},{'scalar','finite','positive'});
        validateattributes(settings.saturationDemandFactor,{'numeric'},{'scalar','finite','>',1});
        validateattributes(settings.recoveryErrorFraction,{'numeric'},{'scalar','finite','>',0,'<',1});
        recorded=obj.Identification.DataSets(2);
        sampleTime=str2double(controller_design.codegen.PIDControllerImplementation.sample_time_text(data));
        phaseCount=ceil(settings.phaseDurationSeconds/sampleTime);
        gain=max(abs(double(data.proportionalGain)),abs(double(data.integralGain))*data.sampleTimeSeconds);
        assert(gain>0,'ControllerVerification:ZeroGain','A nonzero P or I gain is required.');
        demand=settings.saturationDemandFactor*max(abs(limits))/gain;
        recovery=settings.recoveryErrorFraction*demand;
        endpoints=signals.ActuatorInput.active_endpoints(obj.Config.actuators);
        drivenBound=endpoints(end);
        opposingBound=sum(limits)-drivenBound;
        baseline=signals.ActuatorInput.baseline_command(limits);
        direction=sign(drivenBound-baseline);
        labels={ ["baseline","driven saturation","drive recovery"], ...
            ["baseline","opposing saturation","opposing recovery"], ...
            ["driven saturation","direction change","change recovery"], ...
            ["enabled","stopped","re-enabled","zero reference"], ...
            ["driven saturation","reset","drive recovery","zero error"] };
        errors={ [0,demand,-recovery], [0,-demand,recovery], [demand,-demand,recovery], ...
            [recovery,0,recovery,0], [demand,-demand,-recovery,0] };
        errors=cellfun(@(values) direction*values,errors,'UniformOutput',false);
        targets={ [NaN,drivenBound,NaN], [NaN,opposingBound,NaN], ...
            [drivenBound,opposingBound,NaN], nan(1,4), [drivenBound,NaN,NaN,NaN] };
        recoveries={ [NaN,NaN,drivenBound], [NaN,NaN,opposingBound], ...
            [NaN,NaN,opposingBound], nan(1,4), [NaN,NaN,drivenBound,NaN] };
        reversals={ false(1,3),false(1,3),[false,true,true],false(1,4),false(1,4) };
        assert(numel(recorded.OutputSamples)>=numel(labels),'ControllerVerification:RecordedRunsRequired', ...
            'Five real validation runs are required for the independent controller replay scenarios.');
        trials=cell(numel(labels),1);
        for index=1:numel(labels)
            count=phaseCount*numel(labels{index});
            measured=single(recorded.OutputSamples{index}(:,1));
            assert(numel(measured)>=count,'ControllerVerification:RecordedDurationRequired', ...
                'Validation run %d must contain at least %.3f seconds of real filtered measurements.',index,count*data.sampleTimeSeconds);
            assert(abs(recorded.IdData.Ts{index}-data.sampleTimeSeconds)<=eps(data.sampleTimeSeconds), ...
                'ControllerVerification:SampleTime','Recorded and controller sample times must agree; sensor records are not resampled.');
            measured=measured(1:count);
            phaseIndex=repelem((1:numel(labels{index})).',phaseCount);
            phase=repelem(labels{index}(:),phaseCount);
            phases=table(labels{index}(:),targets{index}(:),recoveries{index}(:),reversals{index}(:), ...
                'VariableNames',{'Name','TargetBound','RecoveryFrom','IsReversal'});
            requested=measured+single(repelem(errors{index}(:),phaseCount));
            events=[true(count,1),false(count,2)];
            if index==4
                events(phaseIndex==2,1)=false;
                events(phaseIndex==2,2)=true;
                events(phaseCount,3)=true;
                requested(phaseIndex==4)=0;
            end
            if index==5
                events(phaseCount+1,2)=true;
            end
            [reference,enabled,reset]=obj.state(requested,events);
            time=recorded.TimeSeconds{index}(1:count);
            trial=struct('Inputs',[reference,measured,repmat(single(limits),count,1)], ...
                'TimestampUs',uint32(mod(round(time(:)*1e6),2^32)),'Events',events, ...
                'Enabled',enabled,'Reset',reset,'Phase',phase,'PhaseIndex',phaseIndex, ...
                'Phases',phases,'RecordedExperiment',index);
            trials{index}=trial;
        end
        trials=vertcat(trials{:});
        end

        function expected = reference(obj,trial,p,limits)
        count=size(trial.Inputs,1); window=obj.Deadzone.Timing.MeasureSampleCount;
        motion=zeros(count,1,'single'); compensated=trial.Expected;
        lastReset=0;
        for index=1:count
            if trial.Reset(index), lastReset=index; end
            if ~trial.Enabled(index), continue; end
            ready=index-lastReset>window;
            if obj.Policy.position_control()
                if ready
                    elapsed=single(mod(double(trial.TimestampUs(index))-double(trial.TimestampUs(index-window)),2^32))*single(1e-6);
                    motion(index)=(trial.Inputs(index,2)-trial.Inputs(index-window,2))/elapsed;
                end
                demand=trial.Inputs(index,1)-trial.Inputs(index,2);
                if ~ready || abs(demand)<=p(8), continue; end
            else
                if ~trial.Reset(index), motion(index)=trial.Inputs(index,2); end
                demand=trial.Inputs(index,1);
            end
            direction=sign(demand);
            if direction==0 || direction*compensated(index)<=0, continue; end
            if direction>0, breakaway=p(1); hold=p(2); minimum=p(5); else, breakaway=p(3); hold=p(4); minimum=p(6); end
            if ~obj.Policy.position_control() && abs(demand)<minimum, continue; end
            floor=hold;
            if direction*motion(index)<=p(7), floor=breakaway; end
            compensated(index)=direction*max(direction*compensated(index),floor);
        end
        command=min(max(compensated,single(limits(1))),single(limits(2)));
        command(~trial.Enabled | trial.Events(:,3))=0;
        expected=struct('Compensated',compensated,'Command',command,'Motion',motion);
        end
        function [reference,active,reset] = state(obj,requested,events)
        reference=zeros(size(requested),'single'); active=false(size(requested)); reset=active;
        enabled=false; pending=false; target=single(0);
        for index=1:numel(requested)
            if events(index,2), enabled=false; pending=true; end
            if events(index,1)
                if ~enabled, pending=true; end
                target=requested(index);
                enabled=obj.Policy.position_control() || target~=0;
            end
            reference(index)=target; active(index)=enabled; reset(index)=enabled && pending;
            pending=false;
            if events(index,3), enabled=false; pending=true; end
        end
        end
    end
end
