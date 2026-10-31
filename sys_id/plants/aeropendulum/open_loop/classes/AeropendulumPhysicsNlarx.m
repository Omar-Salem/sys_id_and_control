classdef AeropendulumPhysicsNlarx
    % Discrete torque balance in filtered radians relative to hanging.
    methods (Static)
        function model = fit(data, order, delay, modelData, options, inputOrder)
        regressors = AeropendulumPhysicsNlarx.regressors(data,order,delay,modelData,inputOrder);
        first=getexp(data,1);
        initial=idnlarx(data.OutputName,data.InputName,regressors,idLinear,'Ts',first.Ts);
        count=numel(getreg(initial));
        % Preserve the fixed kinematic coefficient and motor-off equilibrium.
        initial.Normalization=struct('RegressorCenter',zeros(1,count), ...
            'RegressorScale',ones(1,count),'OutputCenter',0,'OutputScale',1);
        experimentCount=numel(data.ExperimentName);
        design=cell(experimentCount,1);
        angleIncrement=cell(experimentCount,1);
        for experiment=1:experimentCount
            record=getexp(data,experiment);
            values=getreg(initial,record,'z');
            values=values{:,:};
            design{experiment}=values(:,2:end);
            angleIncrement{experiment}=record.OutputData-values(:,1);
        end
        coefficients=lsqminnorm(vertcat(design{:}),vertcat(angleIncrement{:}));
        mapping=initial.OutputFcn;
        mapping.LinearFcn.InputProjection=eye(count);
        mapping.LinearFcn.Value=[1;coefficients].';
        mapping.LinearFcn.Free=[false,true(1,count-1)];
        mapping.Offset.Value=0;
        mapping.Offset.Free=false;
        initial.OutputFcn=mapping;
        options.Normalize=false;
        model=nlarx(data,initial,options);
        weights=model.OutputFcn.LinearFcn.Value;
        damping=sum(weights(2:order));
        gravity=sum(weights(order+1:2*order-1));
        assert(damping>=0 && gravity>0,'AeropendulumPhysicsNlarx:NonphysicalMechanics', ...
            'Fitted net damping %.6g must be nonnegative and restoring gravity %.6g positive.',damping,gravity);
        model.UserData=struct('DeadzoneCommandUs',modelData.DeadzoneCommandUs);
        model.Notes = {'Torque-balance regressors: fixed inertia, angular-rate damping, nonlinear sine gravity and deadzone-gated thrust.'; ...
            'Second-order mechanics; additional lags approximate actuator/filter memory without a free linear-angle stiffness or output bias.'; ...
            'Net damping and gravity signs are checked; lag coefficients are not a uniquely identified continuous actuator EOM.'; ...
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
        for lag=1:order-1
            regressors(lag+1,1)=customRegressor({output,output},{lag,lag+1},damping);
        end
        regressors=[regressors;customRegressor(data.OutputName,{1:order-1},gravity)];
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
