classdef AeropendulumFitCheckpoint < handle
    properties (SetAccess=private)
        Outcomes
    end
    properties (Access=private)
        Path
        Signature
    end
    methods
        function obj = AeropendulumFitCheckpoint(path,signature,count)
        obj.Path=path;
        obj.Signature=signature;
        obj.Outcomes=cell(count,1);
        if ~isfile(path), return; end
        saved=load(path,'signature','outcomes');
        if all(ismember({'signature','outcomes'},fieldnames(saved))) && ...
                isequaln(saved.signature,signature) && numel(saved.outcomes)==count
            obj.Outcomes=saved.outcomes;
            fprintf('Resuming %d checkpointed nonlinear candidates.\n',sum(~cellfun(@isempty,obj.Outcomes)));
        else
            fprintf('Candidate checkpoint does not match data/settings/source; starting a new search.\n');
        end
        end

        function completed(obj,index,outcome)
        obj.Outcomes{index}=outcome;
        signature=obj.Signature;
        outcomes=obj.Outcomes;
        temporary=[char(obj.Path) '.tmp.mat'];
        save(temporary,'signature','outcomes','-v7.3');
        movefile(temporary,obj.Path,'f');
        fprintf('Checkpoint saved: %d/%d candidates.\n',sum(~cellfun(@isempty,outcomes)),numel(outcomes));
        end
    end
    methods (Static)
        function sources = fitting_sources()
        plantRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));
        packageRoot=fileparts(which('model_fitting.NonlinearCandidateExecutor'));
        files=[dir(fullfile(packageRoot,'*.m')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Model*.m')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Nlarx*.m')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Ode*.m')); ...
            dir(fullfile(plantRoot,'aeropendulum*eom.m')); ...
            dir(fullfile(plantRoot,'open_loop','classes','AeropendulumFitCheckpoint.m'))];
        sources=cell(numel(files),2);
        for k=1:numel(files)
            path=fullfile(files(k).folder,files(k).name);
            sources(k,:)={path,fileread(path)};
        end
        end
    end
end
