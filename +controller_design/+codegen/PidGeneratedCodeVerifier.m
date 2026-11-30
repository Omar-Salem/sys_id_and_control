classdef PidGeneratedCodeVerifier
    % Generated PID versus normal Simulink using recorded filtered measurements.
    methods (Static)
        function report = run(controllerData,sourceFolder,limits,settings,trials)
        sources = dir(fullfile(sourceFolder,'*.c'));
        sourcePaths = fullfile(string({sources.folder}),string({sources.name}));
        wrapper = fullfile(fileparts(mfilename('fullpath')),'templates','controller_replay_mex.c');
        name = 'controller_verification_replay';
        mex('-R2018a','-silent','-outdir',sourceFolder,'-output',name, ...
            ['-I' char(sourceFolder)],wrapper,sourcePaths{:});
        addpath(sourceFolder);
        cleanup = onCleanup(@() controller_design.codegen.PidGeneratedCodeVerifier.unload(sourceFolder,name));
        passed = true; maximum = 0;
        for index = 1:numel(trials)
            trial = trials(index);
            expected = controller_design.codegen.PidGeneratedCodeVerifier.simulate(controllerData,trial);
            actual = controller_verification_replay(trial.Inputs,trial.Enabled,trial.Reset);
            comparison = controller_design.codegen.PidGeneratedCodeVerifier.compare(expected,actual,limits,settings);
            trials(index).Expected = expected;
            trials(index).Actual = actual;
            passed = passed && comparison.Passed;
            maximum = max(maximum,comparison.MaximumAbsoluteError);
        end
        values = vertcat(trials.Actual); phase = vertcat(trials.Phase);
        tolerance = settings.absoluteToleranceOutputSpanFraction*diff(limits);
        interior = values>limits(1)+tolerance & values<limits(2)-tolerance;
        coverage = struct('UpperSaturation',any(abs(values(phase=="upper saturation")-limits(2))<=tolerance), ...
            'LowerSaturation',any(abs(values(phase=="lower saturation")-limits(1))<=tolerance), ...
            'Reversal',any(abs(values(phase=="reversal")-limits(1))<=tolerance), ...
            'UpperRecovery',any(interior(phase=="upper recovery")), ...
            'LowerRecovery',any(interior(phase=="lower recovery")), ...
            'ReversalRecovery',any(interior(phase=="reversal recovery")));
        sustained = true;
        for index = 1:numel(trials)
            for label = ["upper saturation","lower saturation","reversal"]
                selected = find(trials(index).Phase==label);
                if isempty(selected), continue; end
                tail = selected(ceil(numel(selected)/2):end);
                bound = limits(1);
                if label=="upper saturation", bound=limits(2); end
                sustained = sustained && all(abs(trials(index).Actual(tail)-bound)<=tolerance);
            end
        end
        coverage.SustainedLimiting = sustained;
        report = struct('Passed',passed && all(structfun(@(x)x,coverage)), ...
            'MaximumAbsoluteError',maximum,'Coverage',coverage,'Trials',trials, ...
            'Settings',settings,'MeasurementSource',"Recorded filtered identification outputs; imposed host reference and stop commands.");
        end

        function expected = simulate(data,trial)
        expected = zeros(size(trial.Enabled),'single');
        first = 1;
        while first<=numel(expected)
            if ~trial.Enabled(first), first=first+1; continue; end
            last = first;
            while last<numel(expected) && trial.Enabled(last+1) && ~trial.Reset(last+1)
                last=last+1;
            end
            samples = trial.Inputs(first:last,:);
            sampleTime=str2double(controller_design.codegen.PidControllerImplementation.sample_time_text(data));
            time = (0:size(samples,1)-1)'*sampleTime;
            external = Simulink.SimulationData.Dataset;
            names = ["reference","output","outMin","outMax"];
            for port=1:numel(names)
                external=external.addElement(timeseries(samples(:,port),time),names(port));
            end
            simulation=Simulink.SimulationInput(data.modelName);
            simulation=simulation.setExternalInput(external);
            simulation=simulation.setModelParameter('SimulationMode','normal', ...
                'StopTime',num2str(time(end),17),'SaveOutput','on','OutputSaveName','yout', ...
                'SaveFormat','Dataset','ReturnWorkspaceOutputs','on');
            output=sim(simulation);
            expected(first:last)=single(output.yout.getElement(1).Values.Data(:));
            first=last+1;
        end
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
