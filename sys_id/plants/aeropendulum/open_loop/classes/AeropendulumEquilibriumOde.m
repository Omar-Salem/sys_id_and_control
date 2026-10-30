classdef AeropendulumEquilibriumOde
    % Angular-equilibrium ODE initialization and continuous-plant fitting.
    methods (Static)
        function model = fit(data, initial, delaySamples, options, factor)
        experiment = getexp(data,1);
        delayed = model_fitting.DelayedNonlinearModel(initial,delaySamples,experiment.Ts);
        fittingData = delayed.delayed_input(data);
        if factor>1
            fittingData = resample(fittingData,1,factor);
        end
        plant = nlgreyest(fittingData,initial,options);
        % Retain the original sample clock and exact delay for validation/deployment.
        model = model_fitting.DelayedNonlinearModel(plant,delaySamples,experiment.Ts);
        end

        function [model,calibration] = fixed_model(snapshot,sampleRateHz,normalization)
        identification = snapshot.identification;
        assert(identification.TrainingIncludesEquilibriumMap, ...
            'AeropendulumOde:CalibrationNotTraining','Equilibrium calibration must belong to training.');
        map = identification.EquilibriumMap;
        assert(map.ReferenceStable,'AeropendulumOde:UnstableReference','Equilibrium reference must be stable.');
        holds = map.Holds(map.Holds.Stable & map.Holds.Direction=="Ascending",:);
        assert(height(holds)>=3,'AeropendulumOde:InsufficientEquilibria', ...
            'At least three stable ascending equilibria are required.');
        deadband = (map.Deadzone.LowerBoundUs-identification.Coordinates.InputOffsetUs)/normalization.CommandSpanUs;
        command = (holds.CommandUs-identification.Coordinates.InputOffsetUs)/normalization.CommandSpanUs;
        effective = max(0,command-deadband);
        validateattributes(deadband,{'numeric'},{'scalar','finite','nonnegative'});
        assert(all(effective>0),'AeropendulumOde:InvalidPoweredHolds','Powered equilibria must exceed deadband.');
        outputs = identification.Training.OutputData;
        if ~iscell(outputs), outputs={outputs}; end
        angles = vertcat(outputs{:});
        [~,peak] = max(abs(angles));
        direction = sign(angles(peak));
        coefficients = lsqnonneg([ones(size(effective)),effective,effective.^2], ...
            sin(deg2rad(holds.AngleFromHangingDegrees)));
        modelData = normalization;
        modelData.NormalizedDeadband = deadband;
        modelData.Direction = direction;
        dynamics=snapshot.systemDynamics;
        frequency=double(dynamics.NaturalFrequencyRadPerSecond);
        dampingRatio=double(dynamics.DampingRatio);
        validateattributes(frequency,{'numeric'},{'scalar','finite','positive'});
        validateattributes(dampingRatio,{'numeric'},{'scalar','finite','positive'});
        validateattributes(sampleRateHz,{'numeric'},{'scalar','finite','positive'});
        assert(any(isfinite(angles) & abs(angles)>eps),'AeropendulumIdentification:NoResponse', ...
            'Training captures contain no usable angular response.');
        % Correct the local natural-frequency seed for gravity curvature at the step equilibrium.
        equilibriumAngle = snapshot.systemDynamics.YDelta;
        curvature = cos(equilibriumAngle);
        validateattributes(curvature,{'numeric'},{'scalar','finite','positive'});
        gravity = frequency^2/curvature;
        dampingSeed=2*dampingRatio*frequency;
        ringdownSeed=false;
        friction=[0;0]; modelData.FrictionSpeedScale=1;
        if ismember('ringdown',fieldnames(snapshot)) && snapshot.ringdown.Usable
            gravity=snapshot.ringdown.GravityGain;
            dampingSeed=snapshot.ringdown.Damping;
            friction=[snapshot.ringdown.Coulomb;snapshot.ringdown.QuadraticDrag];
            modelData.FrictionSpeedScale=snapshot.ringdown.FrictionSpeedScale;
            ringdownSeed=true;
        end
        initial=zeros(3,numel(outputs));
        for experiment=1:numel(outputs)
            initial(1,experiment)=outputs{experiment}(1);
        end
        model = idnlgrey('aeropendulum_equilibrium_eom',[1 1 3], ...
            [gravity;dampingSeed;coefficients;0.1;friction], ...
            initial,0);
        model.FileArgument = {modelData};
        names = {'gravityGain','damping','onsetRatio','linearRatio','quadraticRatio', ...
            'actuatorTimeConstantSeconds','coulombPerInertia','quadraticDragPerInertia'};
        for index = 1:numel(names)
            model.Parameters(index).Name = names{index};
            model.Parameters(index).Minimum = 0;
            model.Parameters(index).Fixed = (index>=3 && index<=5) || (index>=7 && friction(index-6)==0);
        end
        model.Parameters(1).Minimum = eps;
        model.Parameters(6).Minimum = 1/sampleRateHz;
        model.Parameters(6).Maximum = 5;
        model.InputName = identification.Training.InputName;model.InputUnit = identification.Training.InputUnit;
        model.OutputName = identification.Training.OutputName;model.OutputUnit = identification.Training.OutputUnit;
        model.TimeUnit = 's';
        model.Notes = {'Measured angular-equilibrium onset; nonnegative actuator ratios and dissipative friction.'; ...
            'Calibration belongs to training. Filtered measurements only.'};
        calibration = struct('Holds',holds,'NormalizedDeadband',deadband, ...
            'Direction',direction,'Coefficients',coefficients,'GravitySeed',gravity, ...
            'DampingSeed',dampingSeed,'RingdownSeedUsed',ringdownSeed);
        end
    end
end
