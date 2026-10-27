classdef AeropendulumOfflineSearch
    % Temporary saved-data workbench. Production selection policy is unchanged.
    methods (Static)
        function [modelFit, preprocessing] = run(snapshot, datasetPath, archivePath)
        archive = load(archivePath);
        assert(strcmp(AeropendulumOfflineSearch.digest(datasetPath),archive.datasetHash), ...
            'AeropendulumOfflineSearch:SnapshotMismatch','Candidate archive belongs to another dataset.');
        factor = archive.factor;
        training = resample(snapshot.identification.Training,1,factor);
        validation = resample(snapshot.identification.Validation,1,factor);
        outcomes = archive.outcomes;
        % Refine successful block models rather than repeat the exhaustive grid.
        seeds = {};
        for family = ["piecewise-hw","quadratic-hammerstein"]
            eligible = find(cellfun(@(o) ~isempty(o.Row) && o.Row.Family == family,outcomes));
            losses = cellfun(@(o) o.Row.Validation.MeanNrmse,outcomes(eligible));
            [~,order] = sort(losses);
            count = min(numel(order),1+2*(family == "piecewise-hw"));
            seeds = [seeds; outcomes(eligible(order(1:count)))]; %#ok<AGROW>
        end
        options = nlhwOptions('Display','off');
        options.SearchOptions.MaxIterations = 100;
        specifications = struct('Name',{},'Family',{},'Fit',{});
        for index = 1:numel(seeds)
            row = seeds{index}.Row;
            specifications(index) = struct('Name',row.Name+" refinement", ...
                'Family',row.Family,'Fit',@(data) nlhw(data,row.Model,options));
        end
        checkpointRoot = fullfile(fileparts(datasetPath),'offline_model_checkpoints');
        if ~isfolder(checkpointRoot), mkdir(checkpointRoot); end
        identity = struct('Dataset',archive.datasetHash,'Factor',factor, ...
            'Archive',AeropendulumOfflineSearch.digest(archivePath), ...
            'Source',fileread(which('AeropendulumOfflineSearch')));
        refined = cell(numel(seeds),1);
        for index = 1:numel(seeds)
            path = fullfile(checkpointRoot,sprintf('candidate_%d.mat',index));
            if isfile(path)
                saved = load(path);
                if isequal(saved.identity,identity), refined{index} = saved.outcome; end
            end
        end
        pending = find(cellfun(@isempty,refined));
        settings = archive.settings;
        if ~isempty(pending)
            observer = @(index,outcome) AeropendulumOfflineSearch.checkpoint( ...
                checkpointRoot,pending(index),outcome,identity);
            [completed,mode] = model_fitting.NonlinearCandidateExecutor.run( ...
                specifications(pending),training,validation,settings,true, ...
                Completed=observer,RandomSeeds=pending(:).'-1);
            for index = 1:numel(pending)
                refined{pending(index)} = completed{index};
                observer(index,completed{index});
            end
        else
            mode = "Saved parallel candidates";
            fprintf('Reusing all %d completed refinements.\n',numel(refined));
        end
        outcomes = [outcomes;refined];
        % Research objective: minimize validation loss. Output spread is reported,
        % but is not treated as permission to discard 20 percentage points of fit.
        settings.ValidationPracticalEquivalenceNrmse = 0;
        fprintf('Offline research selection: zero practical-equivalence allowance.\n');
        test = resample(snapshot.identification.Test,1,factor);
        modelFit = model_fitting.NonlinearModelComparison().select( ...
            outcomes,validation,test,settings,mode);
        modelFit.SearchOutcomes = outcomes;
        original = getexp(snapshot.identification.Training,1);
        preprocessing = struct('Method',"iddata resample; anti-alias filtering on inputs and filtered outputs", ...
            'DecimationFactor',factor,'OriginalSampleTimeSeconds',original.Ts, ...
            'FittingSampleTimeSeconds',original.Ts*factor,'DatasetHash',archive.datasetHash, ...
            'ArchivePath',archivePath,'CheckpointRoot',checkpointRoot);
        fprintf('Selected %s: worst validation %.2f%%; worst held-out test %.2f%%.\n', ...
            modelFit.BestCandidateName,modelFit.BestCandidate.Validation.MinimumFitPercent, ...
            modelFit.TestMetrics.MinimumFitPercent);
        end
    end
    methods (Static, Access=private)
        function checkpoint(root,index,outcome,identity)
        path = fullfile(root,sprintf('candidate_%d.mat',index));
        temporary = path+".tmp.mat";
        save(temporary,'outcome','identity');
        movefile(temporary,path,'f');
        end

        function hash = digest(path)
        stream = fopen(path,'rb');
        assert(stream >= 0,'AeropendulumOfflineSearch:ReadFailed','Cannot read %s.',path);
        cleanup = onCleanup(@() fclose(stream)); %#ok<NASGU>
        digest = java.security.MessageDigest.getInstance('SHA-256');
        digest.update(fread(stream,Inf,'*uint8'));
        hash = lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
        end
    end
end
