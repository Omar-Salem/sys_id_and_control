classdef AeropendulumPhysicsNlarx
    % Discrete torque balance in filtered radians relative to hanging.
    methods (Static)
        function model=fit_bounded(data,delay,modelData,options)
        validateattributes(delay,{'numeric'},{'scalar','finite','integer','nonnegative'});
        mechanics=modelData.Mechanics;
        validateattributes(mechanics.DampingPerSecond,{'numeric'},{'scalar','finite','nonnegative'});
        validateattributes(mechanics.GravityPerSecondSquared,{'numeric'},{'scalar','finite','positive'});
        assert(mechanics.Accepted,'AeropendulumPhysicsNlarx:MechanicalEvidence', ...
            'Accepted ringdowns are required before fitting powered dynamics.');
        first=getexp(data,1);
        sampleTime=first.Ts;
        thrustMap=modelData.ThrustMapNewton;
        for experiment=1:numel(data.ExperimentName)
            record=getexp(data,experiment);
            AeropendulumPhysicsNlarx.thrust_values(record.InputData,thrustMap);
        end
        outputName=data.OutputName{1};
        inputName=data.InputName{1};
        thrustExpression=sprintf('ppval(mkpp(%s,%s),command)',mat2str(thrustMap.breaks,17),mat2str(thrustMap.coefs,17));
        regressors=customRegressor({outputName,outputName},{1,2},@(recent,previous)2*recent-previous);
        regressors=[regressors;customRegressor({outputName,outputName},{1,2},str2func(sprintf('@(recent,previous) -(%.17g)*(recent-previous)',sampleTime)))];
        regressors=[regressors;customRegressor(outputName,{1},str2func(sprintf('@(angle) -(%.17g)*sin(angle)',sampleTime^2)))];
        for direction=1:2
            if direction==1
                gate='(recent>=previous)';
            else
                gate='(recent<previous)';
            end
            fn=str2func(sprintf('@(recent,previous,command) -(%.17g)*(recent-previous).*sqrt(%s).*%s',sampleTime,thrustExpression,gate));
            regressors=[regressors;customRegressor({outputName,outputName,inputName},{1,2,delay},fn)]; %#ok<AGROW>
        end
        regressors=[regressors;customRegressor({outputName,inputName},{1,delay},str2func(sprintf('@(angle,command) (%.17g)*(%s).*cos(angle).^2',sampleTime^2,thrustExpression)))];
        regressors=[regressors;customRegressor({outputName,inputName},{1,delay},str2func(sprintf('@(angle,command) (%.17g)*(%s).*sin(angle)',sampleTime^2,thrustExpression)))];
        regressors=[regressors;customRegressor({outputName,outputName,outputName,inputName},{1,2,3,delay},str2func(sprintf('@(recent,previous,earlier,command) (recent-2*previous+earlier+(%.17g)*(previous-earlier)+(%.17g)*sin(previous)).*((%s)>0)',modelData.Mechanics.DampingPerSecond*sampleTime,modelData.Mechanics.GravityPerSecondSquared*sampleTime^2,thrustExpression)))];
        for direction=1:2
            if direction==1
                gate='(previous>=earlier)';
            else
                gate='(previous<earlier)';
            end
            fn=str2func(sprintf('@(previous,earlier,command) (%.17g)*(previous-earlier).*sqrt(%s).*%s',sampleTime,thrustExpression,gate));
            regressors=[regressors;customRegressor({outputName,outputName,inputName},{2,3,delay+1},fn)]; %#ok<AGROW>
        end
        allY=vertcat(data.OutputData{:});
        allU=vertcat(data.InputData{:});
        powered=ppval(thrustMap,allU)>0;
        center=median(allY(powered));
        angleScale=std(allY(powered));
        velocities=cellfun(@(x)diff(x)/sampleTime,data.OutputData,'UniformOutput',false);
        rateScale=std(vertcat(velocities{:}));
        assert(angleScale>0 && rateScale>0,'BoundedNlarx:Excitation','Angle and angular-rate excitation are required.');
        angleTerm=sprintf('tanh((recent-(%.17g))/(%.17g))',center,angleScale);
        rateTerm=sprintf('tanh((recent-previous)/(%.17g))',sampleTime*rateScale);
        terms={angleTerm,rateTerm,[angleTerm '.*' rateTerm]};
        for term=1:numel(terms)
            fn=str2func(sprintf('@(recent,previous,command) (%.17g)*(%s).*(%s)',sampleTime^2,thrustExpression,terms{term}));
            regressors=[regressors;customRegressor({outputName,outputName,inputName},{1,2,delay},fn)]; %#ok<AGROW>
        end
        fn=str2func(sprintf('@(recent,previous,command) (%.17g)*(%s).*(%s).^2',sampleTime^2,thrustExpression,rateTerm));
        regressors=[regressors;customRegressor({outputName,outputName,inputName},{1,2,delay},fn)];
        initial=idnlarx(data.OutputName,data.InputName,regressors,idLinear,'Ts',sampleTime);
        count=numel(regressors);
        initial.Normalization=struct('RegressorCenter',zeros(1,count),'RegressorScale',ones(1,count),'OutputCenter',0,'OutputScale',1);
        weights=zeros(1,count);
        weights(1:3)=[1 modelData.Mechanics.DampingPerSecond modelData.Mechanics.GravityPerSecondSquared];
        free=false(1,count);
        free(4:8)=true;
        design=cell(numel(data.ExperimentName),1);
        response=design;
        for experiment=1:numel(design)
            record=getexp(data,experiment);
            values=getreg(initial,record,'z');
            values=values{:,:};
            design{experiment}=values(:,free);
            response{experiment}=record.OutputData-values(:,1:3)*weights(1:3).';
        end
        weights(free)=lsqminnorm(vertcat(design{:}),vertcat(response{:})).';
        options.Normalize=false;
        % Regressor groups end at motor memory, damping memory, bounded
        % interactions and squared bounded rate, respectively.
        % Continuation unlocks one physical correction group at a time.
        for lastFree=[8 10 13 14]
            free=false(1,count);
            free(4:lastFree)=true;
            if lastFree==10
                weights(9:10)=weights(8)*weights(4:5);
            end
            mapping=initial.OutputFcn;
            mapping.LinearFcn.InputProjection=eye(count);
            mapping.LinearFcn.Value=weights;
            mapping.LinearFcn.Free=free;
            mapping.Offset.Value=0;
            mapping.Offset.Free=false;
            initial.OutputFcn=mapping;
            initial=nlarx(data,initial,options);
            weights=initial.OutputFcn.LinearFcn.Value;
        end
        model=initial;
        model.UserData=modelData;
        model.Notes={'Fixed motor-off kinematics, damping and gravity; calibrated thrust-weighted powered interactions.'; ...
            'Bounded angle/rate interactions and motor/damping memory; eleven fitted coefficients.'};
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
