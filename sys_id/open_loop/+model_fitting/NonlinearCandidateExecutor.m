classdef NonlinearCandidateExecutor
    % Independent training/validation jobs; no held-out test data reaches workers.
    methods (Static)
        function [outcomes, mode] = run(specifications, training, validation, settings, useParallel, options)
        arguments
            specifications struct
            training
            validation
            settings struct
            useParallel (1,1) logical
            options.Completed (1,1) function_handle = @(index,outcome) []
            options.RandomSeeds (1,:) double = []
        end
        count = numel(specifications);
        outcomes = cell(count,1);
        seeds = options.RandomSeeds;
        if isempty(seeds), seeds = 0:count-1; end
        validateattributes(seeds,{'numeric'},{'numel',count,'finite','integer','nonnegative'});
        observer = options.Completed;
        mode = "Serial";
        useWorkers = useParallel && count > 1 && model_fitting.NonlinearCandidateExecutor.parallel_available();
        if useWorkers
            mode = "Parallel";
            queue = parallel.pool.DataQueue;
            afterEach(queue, @(message) fprintf('%s\n', message));
            progress = @(message) send(queue, message);
            completed = parallel.pool.DataQueue;
            afterEach(completed, @(event) observer(event.Index,event.Outcome));
        else
            progress = @(message) fprintf('%s\n',message);
        end
        fprintf('Nonlinear model search: %d candidates; %s execution.\n',count,lower(mode));
        if useWorkers
            parfor index = 1:count
                outcomes{index} = model_fitting.NonlinearCandidateExecutor.fit( ...
                    specifications(index),training,validation,settings,seeds(index),progress);
                send(completed,struct('Index',index,'Outcome',outcomes{index}));
            end
            while completed.QueueLength > 0, drawnow; end
        else
            for index = 1:count
                outcomes{index} = model_fitting.NonlinearCandidateExecutor.fit( ...
                    specifications(index),training,validation,settings,seeds(index),progress);
                observer(index,outcomes{index});
            end
        end
        end

        function outcome = fit(spec, training, validation, settings, seed, progress)
        started = tic;
        previous = rng;
        restore = onCleanup(@() rng(previous)); %#ok<NASGU>
        rng(seed,'twister');
        outcome = struct('State',"Failed",'Row',[],'Failure',[],'RandomSeed',seed);
        progress("Fitting nonlinear candidate: "+spec.Name);
        try
            model = spec.Fit(training);
            options = compareOptions('InitialCondition','z');
            metrics = model_fitting.ModelFitMetrics.evaluate_dataset(validation,model,options);
            complexity = nparams(model,'free');
            validateattributes(complexity,{'numeric'},{'scalar','finite','nonnegative'});
            try
                residuals = model_fitting.ModelFitMetrics.residual_diagnostics( ...
                    validation,model,settings.ResidualMaximumLagSamples);
            catch residualError
                residuals = model_fitting.ModelFitMetrics.unavailable_residual_diagnostics(residualError.message);
            end
            outcome.Row = struct('Name',spec.Name,'Family',spec.Family,'Model',model, ...
                'Validation',metrics,'FreeParameterCount',complexity,'ResidualDiagnostics',residuals);
            outcome.State = "Accepted";
            if metrics.MinimumFitPercent < settings.MinimumValidationFitPercent
                outcome.State = "Rejected";
            end
            status = "Eligible";
            if outcome.State == "Rejected", status = "Rejected"; end
            progress(sprintf('%s: %s; worst validation fit %.4g%% (screening minimum %.2f%%).', ...
                spec.Name,status,metrics.MinimumFitPercent,settings.MinimumValidationFitPercent));
        catch exception
            outcome.Failure = struct('Name',spec.Name,'Message',string(exception.message));
            progress("Failed nonlinear candidate "+spec.Name+": "+string(exception.message));
        end
        outcome.FitSeconds = toc(started);
        progress(sprintf('Finished %s in %.1f s.',spec.Name,outcome.FitSeconds));
        end
    end
    methods (Static, Access = private)
        function available = parallel_available()
        available = ~isempty(ver('parallel')) && license('test','Distrib_Computing_Toolbox');
        if ~available
            return
        end
        try
            pool = gcp('nocreate');
            if isempty(pool)
                pool = parpool('Processes');
            end
            if isa(pool,'parallel.ThreadPool')
                warning('NonlinearComparison:ProcessPoolRequired', ...
                    'Nonlinear estimation requires a process pool; using serial execution with the existing thread pool.');
                available = false;
            end
        catch exception
            warning('NonlinearComparison:ParallelUnavailable', ...
                'Could not start the parallel pool; using serial execution. %s',exception.message);
            available = false;
        end
        end
    end
end
