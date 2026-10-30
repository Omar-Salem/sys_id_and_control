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
        % The long staircase calibrates the ODE; do not let its steady holds
        % dominate the dynamic NLARX objective. Retain excitation and ringdown.
        data = getexp(data,find(~strcmp(data.ExperimentName,'equilibrium_map_training')));
        regressors = AeropendulumPhysicsNlarx.regressors(data, order, delay, normalization, inputOrder);
        if order<=2
            model = nlarx(data, regressors, idLinear, options);
        else
            % Grow the stable lower-order model without changing its initial
            % response. Cold higher-order initialization finds poor local minima.
            baseline=AeropendulumPhysicsNlarx.fit(data,order-1,delay,normalization,options,inputOrder);
            initial=baseline;
            initial.Regressors=regressors;
            coefficients=initial.OutputFcn.LinearFcn.InputProjection*baseline.OutputFcn.LinearFcn.Value(:);
            initial.OutputFcn=idLinear;
            mapping=initial.OutputFcn;
            mapping.LinearFcn.InputProjection=eye(numel(coefficients));
            mapping.LinearFcn.Value=coefficients';
            mapping.Offset.Value=baseline.OutputFcn.Offset.Value;
            initial.OutputFcn=mapping;
            scaling=baseline.Normalization;
            scaling.RegressorCenter=[scaling.RegressorCenter(1:order-1),0,scaling.RegressorCenter(order:end)];
            scaling.RegressorScale=[scaling.RegressorScale(1:order-1),1,scaling.RegressorScale(order:end)];
            initial.Normalization=scaling;
            options.SearchMethod='lm';
            model=nlarx(data,initial,options);
        end
        model.Notes = {'Small-angle physics-informed regressors: angle history, normalized command and its square.'; ...
            'Output history represents local inertia, damping and linearized gravity; no independent near-redundant sine coefficient.'; ...
            'Actuator coefficients are estimated from excitation and accepted ringdown training; equilibrium-map holds calibrate the separate EOM candidate.'};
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
