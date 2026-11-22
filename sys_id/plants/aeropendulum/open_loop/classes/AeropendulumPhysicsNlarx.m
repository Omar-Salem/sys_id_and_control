classdef AeropendulumPhysicsNlarx
    % Discrete torque balance in filtered radians relative to hanging.
    properties (Constant)
        % Spread command taps relative to the inferred short input order.
        CommandHistoryMultipliers = [1 2.5 5 10]
    end
    methods (Static)
        function model = fit_with_command_memory(data, order, delay, modelData, options, inputOrder)
        seed = AeropendulumPhysicsNlarx.fit(data,order,delay,modelData,options,inputOrder);
        first = getexp(data,1);
        lags = delay + unique(round(inputOrder*AeropendulumPhysicsNlarx.CommandHistoryMultipliers));
        regressors = seed.Regressors;
        weights = seed.OutputFcn.LinearFcn.Value;
        free = seed.OutputFcn.LinearFcn.Free;
        regressors = [regressors;AeropendulumPhysicsNlarx.thrust_regressor( ...
            data.InputName,lags,first.Ts,modelData.ThrustMapNewton)];
        weights = [weights zeros(1,numel(lags))];
        free = [free true(1,numel(lags))];
        initial = idnlarx(data.OutputName,data.InputName,regressors,idLinear,'Ts',first.Ts);
        count = numel(weights);
        initial.Normalization = struct('RegressorCenter',zeros(1,count), ...
            'RegressorScale',ones(1,count),'OutputCenter',0,'OutputScale',1);
        mapping = initial.OutputFcn;
        mapping.LinearFcn.InputProjection = eye(count);
        mapping.LinearFcn.Value = weights;
        mapping.LinearFcn.Free = free;
        mapping.Offset.Value = 0;
        mapping.Offset.Free = false;
        initial.OutputFcn = mapping;
        options.Normalize = false;
        model = nlarx(data,initial,options);
        model.UserData = seed.UserData;
        model.Notes = [seed.Notes; {'Additional spaced command history is initialized at zero after the short-history fit.'}];
        end

        function model = fit(data, order, delay, modelData, options, inputOrder)
        for experiment=1:numel(data.ExperimentName)
            record=getexp(data,experiment);
            AeropendulumPhysicsNlarx.thrust_values(record.InputData,modelData.ThrustMapNewton);
        end
        regressors = AeropendulumPhysicsNlarx.regressors(data,order,delay,modelData,inputOrder);
        first=getexp(data,1);
        initial=idnlarx(data.OutputName,data.InputName,regressors,idLinear,'Ts',first.Ts);
        count=numel(getreg(initial));
        % Preserve the fixed kinematic coefficient and motor-off equilibrium.
        initial.Normalization=struct('RegressorCenter',zeros(1,count), ...
            'RegressorScale',ones(1,count),'OutputCenter',0,'OutputScale',1);
        mechanics=modelData.Mechanics;
        validateattributes(mechanics.DampingPerSecond,{'numeric'},{'scalar','finite','nonnegative'});
        validateattributes(mechanics.GravityPerSecondSquared,{'numeric'},{'scalar','finite','positive'});
        assert(mechanics.Accepted && mechanics.SampleTimeSeconds==first.Ts, ...
            'AeropendulumPhysicsNlarx:MechanicalEvidence','Accepted ringdowns must match the powered sample time.');
        fixed=[1,2,order+1];
        weights=zeros(count,1);
        weights(fixed)=[1;mechanics.DampingPerSecond;mechanics.GravityPerSecondSquared];
        free=true(count,1);
        free(fixed)=false;
        experimentCount=numel(data.ExperimentName);
        design=cell(experimentCount,1);
        response=cell(experimentCount,1);
        for experiment=1:experimentCount
            record=getexp(data,experiment);
            values=getreg(initial,record,'z');
            values=values{:,:};
            design{experiment}=values(:,free);
            response{experiment}=record.OutputData-values(:,fixed)*weights(fixed);
        end
        weights(free)=lsqminnorm(vertcat(design{:}),vertcat(response{:}));
        mapping=initial.OutputFcn;
        mapping.LinearFcn.InputProjection=eye(count);
        mapping.LinearFcn.Value=weights.';
        mapping.LinearFcn.Free=free.';
        mapping.Offset.Value=0;
        mapping.Offset.Free=false;
        initial.OutputFcn=mapping;
        options.Normalize=false;
        model=nlarx(data,initial,options);
        model.UserData=struct('DeadzoneCommandUs',modelData.DeadzoneCommandUs,'Mechanics',mechanics, ...
            'ThrustMapNewton',modelData.ThrustMapNewton);
        model.Notes = {'Torque-balance regressors: fixed inertia and ringdown-constrained motor-off damping and sine gravity.'; ...
            'Additional angle/rate history terms are gated by powered command; motor-off dynamics retain the ringdown coefficients.'; ...
            'Motor-off coefficients are sampled filtered ratios, not separate continuous inertia, mgl or friction estimates.'; ...
            'Measured static thrust shape is fixed; thrust-history gains and delay are fitted to filtered pendulum data.'; ...
            'The arm-response threshold gates powered mechanical corrections, not the measured thrust map.'};
        end

        function regressors = regressors(data, order, delay, modelData, inputOrder)
        validateattributes(order,{'numeric'},{'scalar','finite','integer','>=',2});
        validateattributes(inputOrder,{'numeric'},{'scalar','finite','integer','positive'});
        validateattributes(delay,{'numeric'},{'scalar','finite','integer','nonnegative'});
        validateattributes(modelData.MotorOffCommandUs,{'numeric'},{'scalar','finite'});
        validateattributes(modelData.DeadzoneCommandUs,{'numeric'}, ...
            {'scalar','finite','>=',modelData.MotorOffCommandUs});
        if numel(data.InputName)~=1 || numel(data.OutputName)~=1
            error('AeropendulumPhysicsNlarx:SingleChannelRequired', ...
                'Pendulum regressors require one input and one filtered angle output.');
        end
        first=getexp(data,1);
        sampleTime=first.Ts;
        validateattributes(sampleTime,{'numeric'},{'scalar','positive','finite'});
        output=data.OutputName{1};
        regressors=customRegressor({output,output},{1,2},@(recent,previous)2*recent-previous);
        damping=str2func(sprintf('@(recent,previous) -(%.17g)*(recent-previous)',sampleTime));
        gravity=str2func(sprintf('@(angle) -(%.17g)*sin(angle)',sampleTime^2));
        % Separate lag pairs avoid a Cartesian product of unrelated histories.
        regressors=repmat(regressors,order,1);
        regressors(2,1)=customRegressor({output,output},{1,2},damping);
        poweredDamping=str2func(sprintf('@(recent,previous,command) -(%.17g)*(recent-previous).*(command>(%.17g))', ...
            sampleTime,modelData.DeadzoneCommandUs));
        for lag=2:order-1
            regressors(lag+1,1)=customRegressor({output,output,data.InputName{1}}, ...
                {lag,lag+1,delay},poweredDamping);
        end
        regressors=[regressors;customRegressor(data.OutputName,{1},gravity)];
        poweredGravity=str2func(sprintf('@(angle,command) -(%.17g)*sin(angle).*(command>(%.17g))', ...
            sampleTime^2,modelData.DeadzoneCommandUs));
        for lag=2:order-1
            regressors=[regressors;customRegressor({output,data.InputName{1}}, ...
                {lag,delay},poweredGravity)]; %#ok<AGROW>
        end
        inputLags=delay+(0:inputOrder-1);
        regressors=[regressors;AeropendulumPhysicsNlarx.thrust_regressor( ...
            data.InputName,inputLags,sampleTime,modelData.ThrustMapNewton)];
        end

        function regressor = thrust_regressor(inputName,lags,sampleTime,thrustMap)
        % Recorded commands are range-checked before fitting. The estimator
        % perturbs boundary inputs for numerical derivatives; evaluate the
        % polynomial directly here so those probes retain the endpoint slope.
        % Embed calibration so saved models are self-contained.
        force=str2func(sprintf( ...
            '@(command) (%.17g)*ppval(mkpp(%s,%s),command)', ...
            sampleTime^2,mat2str(thrustMap.breaks,17),mat2str(thrustMap.coefs,17)));
        regressor=customRegressor(inputName,{lags},force);
        end

        function thrust = thrust_values(command,thrustMap)
        assert(all(isfinite(command(:))) && all(command(:)>=thrustMap.breaks(1)) && ...
            all(command(:)<=thrustMap.breaks(end)), ...
            'AeropendulumPhysicsNlarx:ThrustMapRange', ...
            'Commands %.17g..%.17g must remain inside the calibrated thrust-map range %.17g..%.17g.', ...
            min(command(:)),max(command(:)),thrustMap.breaks(1),thrustMap.breaks(end));
        thrust=ppval(thrustMap,command);
        end
    end
end
