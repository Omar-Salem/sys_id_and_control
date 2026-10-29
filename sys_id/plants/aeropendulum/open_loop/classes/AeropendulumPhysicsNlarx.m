classdef AeropendulumPhysicsNlarx
    % Local small-angle dynamics with nonlinear actuator features.
    methods (Static)
        function model = fit(data, order, delay, normalization, options, inputOrder)
        arguments
            data
            order
            delay
            normalization struct
            options
            inputOrder (1,1) double {mustBeInteger,mustBePositive} = order
        end
        regressors = AeropendulumPhysicsNlarx.regressors(data, order, delay, normalization, inputOrder);
        model = nlarx(data, regressors, idLinear, options);
        model.Notes = {'Small-angle physics-informed regressors: angle history, normalized command and its square.'; ...
            'Output history represents local inertia, damping and linearized gravity; no independent near-redundant sine coefficient.'; ...
            'Actuator coefficients are estimated from training data; no fixed deadband is imposed. Nonlinear gravity is retained in the separate EOM candidate.'};
        end

        function regressors = regressors(data, order, delay, normalization, inputOrder)
        arguments
            data
            order
            delay
            normalization struct
            inputOrder (1,1) double {mustBeInteger,mustBePositive} = order
        end
        validateattributes(order, {'numeric'}, {'scalar','finite','integer','positive'});
        validateattributes(delay, {'numeric'}, {'scalar','finite','integer','nonnegative'});
        validateattributes(normalization.CommandSpanUs, {'numeric'}, {'scalar','finite','positive'});
        validateattributes(normalization.MotorOffCommandUs, {'numeric'}, {'scalar','finite'});
        if numel(data.InputName) ~= 1 || numel(data.OutputName) ~= 1
            error('AeropendulumPhysicsNlarx:SingleChannelRequired', ...
                'Physics-informed pendulum regressors require one input and one filtered angle output.');
        end
        inputLags = delay+(0:inputOrder-1);
        off = normalization.MotorOffCommandUs;
        span = normalization.CommandSpanUs;
        % Literal constants let the native Simulink block generate causal
        % regressor blocks instead of an interpreted whole-history function.
        normalized=str2func(sprintf('@(command) (command-(%.17g))/(%.17g)',off,span));
        squared=str2func(sprintf('@(command) ((command-(%.17g))/(%.17g)).^2',off,span));
        regressors = [ ...
            linearRegressor(data.OutputName, {1:order}); ...
            customRegressor(data.InputName, {inputLags}, normalized); ...
            customRegressor(data.InputName, {inputLags}, squared)];
        end
    end
end
