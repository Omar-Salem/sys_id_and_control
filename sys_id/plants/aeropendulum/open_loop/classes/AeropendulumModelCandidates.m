classdef AeropendulumModelCandidates
    % Plant-specific model structures and fitting-source identity.
    methods (Static)
        function specifications = candidates(settings, delayMatrices, modelData)
        arguments
            settings
            delayMatrices cell
            modelData struct
        end
        validateattributes(modelData.CommandSpanUs, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(modelData.MotorOffCommandUs, {'numeric'}, {'scalar','finite'});
        validateattributes(settings.maximumFitIterations, {'numeric'}, ...
            {'scalar', 'integer', 'positive', 'finite'});
        arxOptions = nlarxOptions('Display', 'off', 'Focus', 'simulation');
        arxOptions.SearchOptions.MaxIterations = settings.maximumFitIterations;
        specifications = struct('Name', {}, 'Family', {}, 'InputDelaySamples', {}, 'Fit', {});
        % Both candidates use calibrated command/voltage thrust; compare added voltage corrections.
        for index=1:numel(delayMatrices)
            delays=delayMatrices{index};
            validateattributes(delays,{'numeric'},{'size',[2 2],'finite','integer','nonnegative'});
            for useVoltageCorrection=[false true]
                family="physics-nlarx-calibrated-voltage";
                paths=delays;
                if useVoltageCorrection
                    family="physics-nlarx-voltage-correction";
                end
                specifications(end+1)=struct('Name',family+" path delays "+mat2str(paths), ...
                    'Family',family,'InputDelaySamples',max(paths(:)), ...
                    'Fit',@(data) AeropendulumPhysicsNlarx.fit_bounded( ...
                        data,paths,modelData,arxOptions,useVoltageCorrection)); %#ok<AGROW>
            end
        end
        [~,uniqueIndices]=unique(string({specifications.Name}),'stable');
        specifications=specifications(uniqueIndices);
        end
    end
    methods (Static)
        function sources = fitting_sources()
        plantRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));
        packageRoot=fileparts(fileparts(which('model_fitting.non_linear.NonlinearCandidateExecutor')));
        files=[dir(fullfile(packageRoot,'*.m')); ...
            dir(fullfile(packageRoot,'+non_linear','*.m')); ...
            dir(which('AeropendulumIdentificationWorkflow')); ...
            dir(which('execution.run_candidates')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Model*.m')); ...
            dir(fullfile(plantRoot,'open_loop','classes','*Nlarx*.m')); ...
            dir(which('AeropendulumRingdown')); ...
            dir(which('ThrustStandThrustMap')); ...
            dir(which('execution.CandidateCheckpoint'))];
        sources=cell(numel(files),2);
        for k=1:numel(files)
            path=fullfile(files(k).folder,files(k).name);
            sources(k,:)={path,fileread(path)};
        end
        end
    end
end
