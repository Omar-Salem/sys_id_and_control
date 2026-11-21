classdef PidGeneratedCodeVerifier
    % Host-compiled firmware API compared with normal-mode Simulink simulation.
    methods (Static)
        function report = run(controllerData, sourceFolder, limits, settings)
        validateattributes(limits,{'numeric'},{'vector','numel',2,'finite'});
        assert(limits(1)<0 && limits(2)>0,'ControllerVerification:SignedLimits', ...
            'PID verification requires configured limits spanning zero.');
        validateattributes(settings.phaseDurationSeconds,{'numeric'},{'scalar','finite','positive'});
        validateattributes(settings.relativeTolerance,{'numeric'},{'scalar','finite','positive'});
        validateattributes(settings.absoluteToleranceOutputSpanFraction,{'numeric'},{'scalar','finite','positive'});
        validateattributes(settings.saturationDemandFactor,{'numeric'},{'scalar','finite','>',1});
        validateattributes(settings.recoveryErrorFraction,{'numeric'},{'scalar','finite','>',0,'<',1});
        sampleTime=str2double(num2str(controllerData.sampleTimeSeconds,'%.9g'));
        phaseSamples=ceil(settings.phaseDurationSeconds/sampleTime);
        gain=max(abs(double(controllerData.proportionalGain)), ...
            abs(double(controllerData.integralGain))*sampleTime);
        assert(gain>0,'ControllerVerification:ZeroGain','Verification requires a nonzero P or I gain.');
        demand=settings.saturationDemandFactor*max(abs(limits))/gain;
        recovery=settings.recoveryErrorFraction*demand;
        levels=[0 demand -recovery -demand recovery demand -recovery 0];
        phaseNames=["baseline","upper saturation","upper recovery","lower saturation", ...
            "lower recovery","reversal","reversal recovery","zero error"];
        errorSignal=single(repelem(levels(:),phaseSamples));
        measured=single(recovery*sin(2*pi*(0:numel(errorSignal)-1)'/phaseSamples));
        reference=errorSignal+measured;
        inputs=[reference,measured, ...
            repmat(single(limits(:).'),numel(reference),1)];
        time=(0:size(inputs,1)-1)'*sampleTime;
        external=Simulink.SimulationData.Dataset;
        names=["reference","output","outMin","outMax"];
        for port=1:numel(names)
            external=external.addElement(timeseries(inputs(:,port),time),names(port));
        end
        simulation=Simulink.SimulationInput(controllerData.modelName);
        simulation=simulation.setExternalInput(external);
        simulation=simulation.setModelParameter('SimulationMode','normal', ...
            'StopTime',num2str(time(end),17),'SaveOutput','on', ...
            'OutputSaveName','yout','SaveFormat','Dataset','ReturnWorkspaceOutputs','on');
        result=sim(simulation);
        expected=single(result.yout.getElement(1).Values.Data(:));
        sources=dir(fullfile(sourceFolder,'*.c'));
        sourcePaths=fullfile(string({sources.folder}),string({sources.name}));
        wrapper=fullfile(fileparts(mfilename('fullpath')),'templates','controller_replay_mex.c');
        replayName='controller_verification_replay';
        mex('-R2018a','-outdir',sourceFolder,'-output',replayName, ...
            ['-I' char(sourceFolder)],wrapper,sourcePaths{:});
        addpath(sourceFolder);
        cleanup=onCleanup(@() controller_design.codegen.PidGeneratedCodeVerifier.unload(sourceFolder,replayName));
        actual=controller_verification_replay(inputs);
        report=controller_design.codegen.PidGeneratedCodeVerifier.compare( ...
            expected,actual,limits,settings);
        phase=repelem(phaseNames(:),phaseSamples);
        interior=actual>limits(1)+report.AbsoluteTolerance & actual<limits(2)-report.AbsoluteTolerance;
        coverage=struct('UpperSaturation',any(abs(actual(phase=="upper saturation")-limits(2))<=report.AbsoluteTolerance), ...
            'LowerSaturation',any(abs(actual(phase=="lower saturation")-limits(1))<=report.AbsoluteTolerance), ...
            'Reversal',any(abs(actual(phase=="reversal")-limits(2))<=report.AbsoluteTolerance), ...
            'UpperRecovery',any(interior(phase=="upper recovery")), ...
            'LowerRecovery',any(interior(phase=="lower recovery")), ...
            'ReversalRecovery',any(interior(phase=="reversal recovery")));
        % Require limiting at the end of each hold, not just a derivative spike.
        holdTail=ceil(phaseSamples/2):phaseSamples;
        holdIndices=holdTail'+phaseSamples*[1 3 5];
        coverage.SustainedLimiting=all(abs(double(actual(holdIndices))- ...
            [limits(2) limits(1) limits(2)])<=report.AbsoluteTolerance,'all');
        report.Coverage=coverage;
        report.Passed=report.Passed && all(structfun(@(value) value,coverage));
        report.TimeSeconds=time;
        report.Inputs=inputs;
        report.Phase=phase;
        report.Expected=expected;
        report.Actual=actual;
        report.Settings=settings;
        save(fullfile(sourceFolder,'controller_verification.mat'),'report');
        assert(report.Passed,'ControllerVerification:Failed', ...
            'Generated PID replay failed numerical, output-limit or scenario-coverage checks. See %s.', ...
            fullfile(sourceFolder,'controller_verification.mat'));
        fprintf('Generated PID replay PASSED: maximum absolute error %.9g; absolute tolerance %.9g; relative tolerance %.9g.\n', ...
            report.MaximumAbsoluteError,report.AbsoluteTolerance,report.RelativeTolerance);
        end

        function report = compare(expected,actual,limits,settings)
        expected=double(expected(:));
        actual=double(actual(:));
        assert(isequal(size(expected),size(actual)) && ~isempty(actual), ...
            'ControllerVerification:SampleCount','Replay and Simulink must return the same nonzero sample count.');
        absoluteTolerance=settings.absoluteToleranceOutputSpanFraction*diff(limits);
        tolerance=absoluteTolerance+settings.relativeTolerance*abs(expected);
        absoluteError=abs(actual-expected);
        finite=all(isfinite(expected)) && all(isfinite(actual));
        withinLimits=all(actual>=limits(1)-absoluteTolerance & actual<=limits(2)+absoluteTolerance);
        report=struct('Passed',finite && withinLimits && all(absoluteError<=tolerance), ...
            'Finite',finite,'WithinLimits',withinLimits, ...
            'MaximumAbsoluteError',max(absoluteError),'AbsoluteTolerance',absoluteTolerance, ...
            'RelativeTolerance',settings.relativeTolerance,'SampleCount',numel(actual));
        end

        function unload(sourceFolder,replayName)
        clear(replayName);
        rmpath(sourceFolder);
        end
    end
end
