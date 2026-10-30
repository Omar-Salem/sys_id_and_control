classdef AeropendulumModelCandidates
    % Plant-specific model structures and fitting-source identity.
    methods (Static)
        function specifications = candidates(candidateOrders, settings, delaySamples, modelData)
        arguments
            candidateOrders
            settings
            delaySamples (1, :) double {mustBeFinite, mustBeInteger, mustBeNonnegative}
            modelData struct
        end
        validateattributes(modelData.CommandSpanUs, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(modelData.MotorOffCommandUs, {'numeric'}, {'scalar','finite'});
        validateattributes(candidateOrders, {'numeric'}, ...
            {'vector', 'integer', 'positive', 'finite'});
        validateattributes(settings.maximumFitIterations, {'numeric'}, ...
            {'scalar', 'integer', 'positive', 'finite'});
        arxOptions = nlarxOptions('Display', 'off', 'Focus', 'simulation');
        arxOptions.SearchOptions.MaxIterations = settings.maximumFitIterations;
        specifications = struct('Name', {}, 'Family', {}, 'Fit', {});
        for order = candidateOrders(:).'
          for delay = unique(delaySamples)
            specifications(end + 1) = struct( ...
                'Name', "Physics-informed NLARX order " + order + " delay " + delay, 'Family', "physics-nlarx", ...
                'Fit', @(data) AeropendulumPhysicsNlarx.fit(data, order, delay, modelData, arxOptions)); %#ok<AGROW>
            specifications(end+1) = struct( ...
                'Name', "Physics-informed NLARX na " + order + " nb " + 2*order + " delay " + delay, ...
                'Family', "physics-nlarx-memory", ...
                'Fit', @(data) AeropendulumPhysicsNlarx.fit( ...
                    data,order,delay,modelData,arxOptions,2*order)); %#ok<AGROW>
            if order>1
                specifications(end+1) = struct( ...
                    'Name', "Physics-informed NLARX na " + (order+1) + " nb " + 2*order + " delay " + delay, ...
                    'Family', "physics-nlarx-memory", ...
                    'Fit', @(data) AeropendulumPhysicsNlarx.fit( ...
                        data,order+1,delay,modelData,arxOptions,2*order)); %#ok<AGROW>
            end
          end
        end
        end

    end
    methods (Static)
        function sources = fitting_sources()
        plantRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));
        packageRoot=fileparts(which('model_fitting.NonlinearCandidateExecutor'));
        files=[dir(fullfile(packageRoot,'*.m')); ...
            dir(which('run_aeropendulum_open_loop')); ...
            dir(which('execution.run_candidates')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Model*.m')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Nlarx*.m')); ...
            dir(which('execution.CandidateCheckpoint'))];
        sources=cell(numel(files),2);
        for k=1:numel(files)
            path=fullfile(files(k).folder,files(k).name);
            sources(k,:)={path,fileread(path)};
        end
        end
    end
end
