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
            options.InitialOutcomes cell = {}
            options.MaximumCandidateSeconds (1,1) double {mustBePositive} = Inf
        end
        count = numel(specifications);
        outcomes = options.InitialOutcomes;
        if isempty(outcomes), outcomes=cell(count,1); end
        assert(numel(outcomes)==count,'NonlinearComparison:CheckpointSize','Checkpoint candidate count does not match.');
        outcomes=outcomes(:);
        pending=find(cellfun(@isempty,outcomes));
        seeds = options.RandomSeeds;
        if isempty(seeds), seeds = 0:count-1; end
        validateattributes(seeds,{'numeric'},{'numel',count,'finite','integer','nonnegative'});
        observer = options.Completed;
        mode = "Serial";
        useWorkers = useParallel && ~isempty(pending) && ...
            (count>1 || isfinite(options.MaximumCandidateSeconds)) && model_fitting.non_linear.NonlinearCandidateExecutor.parallel_available();
        if useWorkers
            mode = "Parallel";
            queue = parallel.pool.DataQueue;
            afterEach(queue, @(message) fprintf('%s\n', message));
            progress = @(message) send(queue, message);
        else
            progress = @(message) fprintf('%s\n',message);
        end
        fprintf('Nonlinear model search: %d candidates, %d cached; %s execution.\n',count,count-numel(pending),lower(mode));
        if isfinite(options.MaximumCandidateSeconds) && ~isempty(pending) && ~useWorkers
            error('NonlinearComparison:TimeoutRequiresProcessPool', ...
                'A finite candidate runtime limit requires an available process pool and parallel execution.');
        end
        evaluate=@(index) model_fitting.non_linear.NonlinearCandidateExecutor.fit( ...
            specifications(index),training,validation,settings,seeds(index),progress);
        limit=options.MaximumCandidateSeconds;
        failed=@(index,message) struct('State',"Failed",'Row',[], ...
            'Failure',struct('Name',specifications(index).Name,'Message',replace(string(message),'Exceeded','Candidate exceeded')), ...
            'RandomSeed',seeds(index),'FitSeconds',limit);
        outcomes=execution.run_candidates(evaluate,failed,outcomes,useWorkers, ...
            limit,observer);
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
