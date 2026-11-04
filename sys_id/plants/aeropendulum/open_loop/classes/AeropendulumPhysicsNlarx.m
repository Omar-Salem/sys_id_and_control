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
        for power = 1:2
            force = str2func(sprintf('@(command) (%.17g)*max(0,(command-(%.17g))/(%.17g)).^%d', ...
                first.Ts^2,modelData.DeadzoneCommandUs,modelData.CommandSpanUs,power));
            regressors = [regressors;customRegressor(data.InputName,{lags},force)]; %#ok<AGROW>
            weights = [weights zeros(1,numel(lags))]; %#ok<AGROW>
            free = [free true(1,numel(lags))]; %#ok<AGROW>
        end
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
        model.UserData=struct('DeadzoneCommandUs',modelData.DeadzoneCommandUs,'Mechanics',mechanics);
        model.Notes = {'Torque-balance regressors: fixed inertia and ringdown-constrained motor-off damping and sine gravity.'; ...
            'Additional angle/rate history terms are gated by powered command; motor-off dynamics retain the ringdown coefficients.'; ...
            'Motor-off coefficients are sampled filtered ratios, not separate continuous inertia, mgl or friction estimates.'; ...
            'The deadzone is a fixed candidate assumption, not a threshold estimated or validated by the powered fit.'};
        end

        function regressors = regressors(data, order, delay, modelData, inputOrder)
        validateattributes(order,{'numeric'},{'scalar','finite','integer','>=',2});
        validateattributes(inputOrder,{'numeric'},{'scalar','finite','integer','positive'});
        validateattributes(delay,{'numeric'},{'scalar','finite','integer','nonnegative'});
        validateattributes(modelData.CommandSpanUs,{'numeric'},{'scalar','finite','positive'});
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
        threshold=modelData.DeadzoneCommandUs;
        span=modelData.CommandSpanUs;
        onset=str2func(sprintf('@(command) (%.17g)*(command>(%.17g))',sampleTime^2,threshold));
        effective=str2func(sprintf('@(command) (%.17g)*max(0,(command-(%.17g))/(%.17g))',sampleTime^2,threshold,span));
        squared=str2func(sprintf('@(command) (%.17g)*max(0,(command-(%.17g))/(%.17g)).^2',sampleTime^2,threshold,span));
        regressors=[regressors; ...
            customRegressor(data.InputName,{inputLags},onset); ...
            customRegressor(data.InputName,{inputLags},effective); ...
            customRegressor(data.InputName,{inputLags},squared)];
        end
    end
end
