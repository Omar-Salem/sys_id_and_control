classdef AeropendulumModelCandidates
    % Plant-specific model structures and fitting-source identity.
    methods (Static)
        function specifications = candidates(settings, delaySamples, modelData)
        arguments
            settings
            delaySamples (1, :) double {mustBeFinite, mustBeInteger, mustBeNonnegative}
            modelData struct
        end
        validateattributes(modelData.CommandSpanUs, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(modelData.MotorOffCommandUs, {'numeric'}, {'scalar','finite'});
        validateattributes(settings.maximumFitIterations, {'numeric'}, ...
            {'scalar', 'integer', 'positive', 'finite'});
        arxOptions = nlarxOptions('Display', 'off', 'Focus', 'simulation');
        arxOptions.SearchOptions.MaxIterations = settings.maximumFitIterations;
        specifications = struct('Name', {}, 'Family', {}, 'InputDelaySamples', {}, 'Fit', {});
        % The calibrated thrust map supplies motor-off behavior directly.
        for delay=unique(delaySamples)
            specifications(end+1)=struct( ...
                'Name',"Bounded physics-informed NLARX delay "+delay, ...
                'Family',"physics-nlarx", ...
                'InputDelaySamples',delay, ...
                'Fit',@(data) AeropendulumPhysicsNlarx.fit_bounded( ...
                    data,delay,modelData,arxOptions)); %#ok<AGROW>
        end
        end
    end
    methods (Static)
        function sources = fitting_sources()
        plantRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));
        packageRoot=fileparts(fileparts(which('model_fitting.non_linear.NonlinearCandidateExecutor')));
        files=[dir(fullfile(packageRoot,'*.m')); ...
            dir(fullfile(packageRoot,'+non_linear','*.m')); ...
            dir(which('run_aeropendulum_open_loop')); ...
            dir(which('execution.run_candidates')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Model*.m')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Nlarx*.m')); ...
            dir(which('AeropendulumRingdown')); ...
            dir(which('execution.CandidateCheckpoint'))];
        sources=cell(numel(files),2);
        for k=1:numel(files)
            path=fullfile(files(k).folder,files(k).name);
            sources(k,:)={path,fileread(path)};
        end
        end
    end
end
