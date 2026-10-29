classdef AeropendulumModelInitializer
    methods
        function model = run(~, cfg, systemDynamics, modelData, training)
            % Local step dynamics seed the nonlinear fit; these parameters stay free.
            frequency = double(systemDynamics.NaturalFrequencyRadPerSecond);
            dampingRatio = double(systemDynamics.DampingRatio);
            validateattributes(frequency, {'numeric'}, {'scalar', 'finite', 'positive'});
            validateattributes(dampingRatio, {'numeric'}, {'scalar', 'finite', 'positive'});
            gravityGain = frequency^2;
            damping = 2*dampingRatio*frequency;
            validateattributes(gravityGain, {'numeric'}, {'scalar', 'finite', 'positive'});
            validateattributes(damping, {'numeric'}, {'scalar', 'finite', 'positive'});
            angles = vertcat(training.OutputData{:});
            [~, peakIndex] = max(abs(angles));
            direction = sign(angles(peakIndex));
            responseMagnitude = max(abs(angles));
            if responseMagnitude <= eps
                error("AeropendulumIdentification:NoResponse", ...
                    "Training captures contain no usable angular response.");
            end
            accelerationGain = direction * gravityGain * responseMagnitude;
            model = idnlgrey('aeropendulum_eom', [1 1 3], ...
                [gravityGain; damping; accelerationGain; 0; 0.1; 0], ...
                zeros(3, numel(training.OutputData)), 0);
            model.FileArgument = {modelData};
            parameterNames = {'gravityGain', 'damping', 'linearCommandGain', ...
                'quadraticCommandGain', 'actuatorTimeConstantSeconds', ...
                'normalizedCommandDeadband'};
            for index = 1:numel(parameterNames)
                model.Parameters(index).Name = parameterNames{index};
                model.Parameters(index).Fixed = false;
            end
            model.Parameters(1).Minimum = eps;
            model.Parameters(2).Minimum = 0;
            model.Parameters(5).Minimum = 1 / double(cfg.mcu.sampleRateHz);
            model.Parameters(5).Maximum = 5;
            model.Parameters(6).Minimum = 0;
            model.Parameters(6).Maximum = 0.95;
            model.InputName = training.InputName;
            model.InputUnit = training.InputUnit;
            model.OutputName = training.OutputName;
            model.OutputUnit = training.OutputUnit;
            model.TimeUnit = 's';
            model.Notes = {'Step-derived local dynamics seed free nonlinear parameters.'; ...
                'Actuator lag is modeled here; candidate models add an explicit sampled transport delay.'};
        end
    end
    methods (Static)
        function specifications = candidates(initialModel, candidateOrders, settings, delaySamples, modelData, equilibriumModel)
        arguments
            initialModel
            candidateOrders
            settings
            delaySamples (1, :) double {mustBeFinite, mustBeInteger, mustBeNonnegative}
            modelData struct
            equilibriumModel = []
        end
        validateattributes(modelData.CommandSpanUs, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(modelData.MotorOffCommandUs, {'numeric'}, {'scalar','finite'});
        % Command-based candidates learn actuator behavior from pendulum captures.
        validateattributes(candidateOrders, {'numeric'}, ...
            {'vector', 'integer', 'positive', 'finite'});
        validateattributes(settings.nonlinearUnits, {'numeric'}, ...
            {'scalar', 'integer', 'positive', 'finite'});
        validateattributes(settings.maximumFitIterations, {'numeric'}, ...
            {'scalar', 'integer', 'positive', 'finite'});
        greyOptions = nlgreyestOptions('Display', 'off');
        greyOptions.SearchOptions.MaxIterations = settings.maximumFitIterations;
        arxOptions = nlarxOptions('Display', 'off', 'Focus', 'simulation');
        arxOptions.SearchOptions.MaxIterations = settings.maximumFitIterations;
        hwOptions = nlhwOptions('Display', 'off');
        hwOptions.SearchOptions.MaxIterations = settings.maximumFitIterations;
        specifications = struct('Name', {}, 'Family', {}, 'Fit', {});
        for delay = unique(delaySamples)
            specifications(end+1) = struct('Name', "Equilibrium-curve ODE delay " + delay, ...
                'Family', "equilibrium-idnlgrey", ...
                'Fit', @(data) AeropendulumEquilibriumOde.fit( ...
                    data,equilibriumModel,delay,greyOptions,5)); %#ok<AGROW>
        end
        % Static thrust-map model candidates are temporarily disabled.
        % for delay = unique(delaySamples)
        %     specifications(end+1) = struct('Name', "Thrust-map EOM delay " + delay, ...
        %         'Family', "thrust-map-idnlgrey", ...
        %         'Fit', @(data) model_fitting.DelayedNonlinearModel.fit( ...
        %             data,modelData.ThrustMapInitialModel,delay,greyOptions)); %#ok<AGROW>
        % end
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
            % specifications(end+1) = struct( ...
            %     'Name', "Thrust-map NLARX order " + order + " delay " + delay, ...
            %     'Family', "thrust-map-nlarx", ...
            %     'Fit', @(data) AeropendulumThrustMapModel.fit_nlarx( ...
            %         data,order,delay,modelData.ThrustMap,arxOptions)); %#ok<AGROW>
            specifications(end + 1) = struct( ...
                'Name', "Hammerstein-Wiener order " + order + " delay " + delay, 'Family', "nlhw", ...
                'Fit', @(data) nlhw(data, [order order delay], ...
                    idSigmoidNetwork(settings.nonlinearUnits), ...
                    idSigmoidNetwork(settings.nonlinearUnits), hwOptions)); %#ok<AGROW>
          end
        end
        end
    end
end
