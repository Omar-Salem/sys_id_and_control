classdef AeropendulumModelInitializer
    methods
        function model = run(~, cfg, passiveDynamics, modelData, training)
            gravityGain = double(passiveDynamics.gravityGainEstimate);
            damping = double(passiveDynamics.dampingEstimate);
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
            model = idnlgrey('aeropendulum_nonlinear_eom', [1 1 3], ...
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
        end
    end
end
