classdef AeropendulumThrustMapModel
    % Fixed static calibration shared by dynamic model candidates.
    methods (Static)
        function mapData = load(path, inputOffsetUs, datasets)
        artifact = load(path,'thrustMapFitNewton','thrustMapValidation','verificationRecord');
        required = {'thrustMapFitNewton','thrustMapValidation','verificationRecord'};
        assert(all(ismember(required,fieldnames(artifact))), ...
            'AeropendulumThrustMap:IncompleteArtifact','Static thrust map lacks validation records.');
        assert(artifact.thrustMapValidation.Passed && artifact.verificationRecord.Passed, ...
            'AeropendulumThrustMap:UnverifiedMap', ...
            'Map candidates require accepted calibration and passing independent prediction checks.');
        fit = artifact.thrustMapFitNewton;
        [breaks,coefficients] = unmkpp(fit);
        validateattributes(breaks,{'numeric'},{'vector','finite'});
        assert(numel(breaks)>=2 && all(diff(breaks)>0) && fit.dim==1, ...
            'AeropendulumThrustMap:InvalidMap','Expected a scalar map with increasing command breaks.');
        validateattributes(coefficients,{'numeric'},{'finite'});
        validateattributes(inputOffsetUs,{'numeric'},{'scalar','finite'});
        mapData = struct('FitNewton',fit,'InputOffsetUs',inputOffsetUs,'Path',path);
        for index = 1:numel(datasets)
            inputs = datasets{index}.InputData;
            if ~iscell(inputs), inputs = {inputs}; end
            for experiment = 1:numel(inputs)
                AeropendulumThrustMapModel.evaluate(mapData,inputs{experiment});
            end
        end
        end

        function thrust = evaluate(mapData, command)
        absoluteCommand = command + mapData.InputOffsetUs;
        bounds = mapData.FitNewton.breaks([1 end]);
        assert(all(isfinite(absoluteCommand(:))) && ...
            all(absoluteCommand(:)>=bounds(1) & absoluteCommand(:)<=bounds(2)), ...
            'AeropendulumThrustMap:OutsideCalibration', ...
            'Absolute ESC commands must remain within calibrated limits %.0f..%.0f us.',bounds);
        thrust = ppval(mapData.FitNewton,absoluteCommand);
        end

        function model = initialize(initialModel, mapData, training)
        parameters = initialModel.Parameters;
        commands = training.InputData;
        if ~iscell(commands), commands = {commands}; end
        thrust = AeropendulumThrustMapModel.evaluate(mapData,vertcat(commands{:}));
        peakThrust = max(thrust);
        validateattributes(peakThrust,{'numeric'},{'scalar','finite','positive'});
        gain = parameters(3).Value/peakThrust;
        model = idnlgrey('aeropendulum_thrust_map_eom',[1 1 3], ...
            [parameters(1).Value;parameters(2).Value;gain;parameters(5).Value], ...
            zeros(3,numel(training.ExperimentName)),0);
        model.FileArgument = {mapData};
        names = {'gravityGain','damping','thrustAccelerationGain','actuatorTimeConstantSeconds'};
        sourceIndices = [1 2 3 5];
        for index = 1:numel(names)
            model.Parameters(index).Name = names{index};
            model.Parameters(index).Fixed = false;
            model.Parameters(index).Minimum = parameters(sourceIndices(index)).Minimum;
            model.Parameters(index).Maximum = parameters(sourceIndices(index)).Maximum;
        end
        model.InputName = training.InputName;
        model.InputUnit = training.InputUnit;
        model.OutputName = training.OutputName;
        model.OutputUnit = training.OutputUnit;
        model.TimeUnit = 's';
        model.Notes = {'Fixed measured static thrust map; free gravity, damping, thrust gain and actuator lag.'};
        end

        function model = fit_nlarx(data, order, delay, mapData, options)
        regressors = [linearRegressor(data.OutputName,{1:order}); ...
            customRegressor(data.InputName,{delay+(0:order-1)}, ...
                @(command) AeropendulumThrustMapModel.evaluate(mapData,command))];
        model = nlarx(data,regressors,idLinear,options);
        model.Notes = {'Small-angle dynamics with fixed static thrust-map input features.'};
        end
    end
end
