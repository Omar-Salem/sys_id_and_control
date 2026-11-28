classdef AeropendulumPhysicsNlarx
    % Discrete torque balance in filtered radians relative to hanging.
    methods (Static)
        function model=fit_bounded(data,delays,modelData,options,useVoltageCorrection)
        validateattributes(delays,{'numeric'},{'size',[2 2],'finite','integer','nonnegative'});
        delay=delays(1,1);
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
            ThrustStandThrustMap.evaluate(record.InputData(:,1),record.InputData(:,2),thrustMap);
        end
        outputName=data.OutputName{1};
        inputName=data.InputName{1};
        voltageName=data.InputName{2};
        currentName=data.OutputName{2};
        thrustExpression=ThrustStandThrustMap.expression(thrustMap);
        regressors=customRegressor({outputName,outputName},{1,2},@(recent,previous)2*recent-previous);
        regressors=[regressors;customRegressor({outputName,outputName},{1,2},str2func(sprintf('@(recent,previous) -(%.17g)*(recent-previous)',sampleTime)))];
        regressors=[regressors;customRegressor(outputName,{1},str2func(sprintf('@(angle) -(%.17g)*sin(angle)',sampleTime^2)))];
        for direction=1:2
            if direction==1
                gate='(recent>=previous)';
            else
                gate='(recent<previous)';
            end
            fn=str2func(sprintf('@(recent,previous,command,voltage) -(%.17g)*(recent-previous).*sqrt(%s).*%s',sampleTime,thrustExpression,gate));
            regressors=[regressors;customRegressor({outputName,outputName,inputName,voltageName},{1,2,delay,delays(1,2)},fn)]; %#ok<AGROW>
        end
        regressors=[regressors;customRegressor({outputName,inputName,voltageName},{1,delay,delays(1,2)},str2func(sprintf('@(angle,command,voltage) (%.17g)*(%s).*cos(angle).^2',sampleTime^2,thrustExpression)))];
        regressors=[regressors;customRegressor({outputName,inputName,voltageName},{1,delay,delays(1,2)},str2func(sprintf('@(angle,command,voltage) (%.17g)*(%s).*sin(angle)',sampleTime^2,thrustExpression)))];
        regressors=[regressors;customRegressor({outputName,outputName,outputName,inputName,voltageName},{1,2,3,delay,delays(1,2)},str2func(sprintf('@(recent,previous,earlier,command,voltage) (recent-2*previous+earlier+(%.17g)*(previous-earlier)+(%.17g)*sin(previous)).*((%s)>0)',modelData.Mechanics.DampingPerSecond*sampleTime,modelData.Mechanics.GravityPerSecondSquared*sampleTime^2,thrustExpression)))];
        for direction=1:2
            if direction==1
                gate='(previous>=earlier)';
            else
                gate='(previous<earlier)';
            end
            fn=str2func(sprintf('@(previous,earlier,command,voltage) (%.17g)*(previous-earlier).*sqrt(%s).*%s',sampleTime,thrustExpression,gate));
            regressors=[regressors;customRegressor({outputName,outputName,inputName,voltageName},{2,3,delay+1,delays(1,2)+1},fn)]; %#ok<AGROW>
        end
        outputs=vertcat(data.OutputData{:});
        inputs=vertcat(data.InputData{:});
        allY=outputs(:,1);
        allU=inputs(:,1);
        powered=ThrustStandThrustMap.evaluate(allU,inputs(:,2),thrustMap)>0;
        center=median(allY(powered));
        angleScale=std(allY(powered));
        velocities=cellfun(@(x)diff(x(:,1))/sampleTime,data.OutputData,'UniformOutput',false);
        rateScale=std(vertcat(velocities{:}));
        assert(angleScale>0 && rateScale>0,'BoundedNlarx:Excitation','Angle and angular-rate excitation are required.');
        angleTerm=sprintf('tanh((recent-(%.17g))/(%.17g))',center,angleScale);
        rateTerm=sprintf('tanh((recent-previous)/(%.17g))',sampleTime*rateScale);
        terms={angleTerm,rateTerm,[angleTerm '.*' rateTerm]};
        for term=1:numel(terms)
            fn=str2func(sprintf('@(recent,previous,command,voltage) (%.17g)*(%s).*(%s)',sampleTime^2,thrustExpression,terms{term}));
            regressors=[regressors;customRegressor({outputName,outputName,inputName,voltageName},{1,2,delay,delays(1,2)},fn)]; %#ok<AGROW>
        end
        fn=str2func(sprintf('@(recent,previous,command,voltage) (%.17g)*(%s).*(%s).^2',sampleTime^2,thrustExpression,rateTerm));
        regressors=[regressors;customRegressor({outputName,outputName,inputName,voltageName},{1,2,delay,delays(1,2)},fn)];
        voltageCenter=modelData.BusVoltageReferenceVolts;
        voltageScale=modelData.BusVoltageScaleVolts;
        validateattributes(voltageScale,{'numeric'},{'scalar','finite','positive'});
        voltageTerm=sprintf('(voltage-(%.17g))/(%.17g)',voltageCenter,voltageScale);
        fn=str2func(sprintf('@(angle,command,voltage) (%.17g)*(%s).*cos(angle).^2.*(%s)', ...
            sampleTime^2,thrustExpression,voltageTerm));
        regressors=[regressors;customRegressor({outputName,inputName,voltageName},{1,delay,delays(1,2)},fn)];
        angleCount=numel(regressors);
        currentRegressors=[customRegressor(currentName,{1},@(current)current); ...
            customRegressor({inputName,voltageName},{delays(2,1),delays(2,2)},str2func(['@(command,voltage) ' thrustExpression])); ...
            customRegressor(voltageName,{delays(2,2)},str2func(['@(voltage) ' voltageTerm]))];
        currentCount=numel(currentRegressors);
        initial=idnlarx(data.OutputName,data.InputName,[regressors;currentRegressors], ...
            [idLinear;idLinear],'Ts',sampleTime);
        usage=initial.RegressorUsage;
        usage{:,:}=false;
        usage{1:angleCount,1}=true;
        usage{angleCount+(1:currentCount),2}=true;
        initial.RegressorUsage=usage;
        initial.Normalization=struct('RegressorCenter',zeros(1,angleCount+currentCount), ...
            'RegressorScale',ones(1,angleCount+currentCount),'OutputCenter',[0 0],'OutputScale',[1 1]);
        weights=zeros(1,angleCount);
        weights(1:3)=[1 modelData.Mechanics.DampingPerSecond modelData.Mechanics.GravityPerSecondSquared];
        design=cell(numel(data.ExperimentName),1);response=design;
        currentDesign=design;currentResponse=design;
        for experiment=1:numel(design)
            record=getexp(data,experiment);
            values=getreg(initial,record,'z');values=values{:,:};
            design{experiment}=values(:,4:8);
            response{experiment}=record.OutputData(:,1)-values(:,1:3)*weights(1:3).';
            currentDesign{experiment}=[values(:,angleCount+(1:currentCount)),ones(size(values,1),1)];
            currentResponse{experiment}=record.OutputData(:,2);
        end
        weights(4:8)=lsqminnorm(vertcat(design{:}),vertcat(response{:})).';
        currentMatrix=vertcat(currentDesign{:});
        currentFree=[true true useVoltageCorrection true];
        currentWeights=zeros(1,currentCount+1);
        currentWeights(currentFree)=lsqminnorm(currentMatrix(:,currentFree),vertcat(currentResponse{:})).';
        mappings=initial.OutputFcn;
        mappings(2).LinearFcn.InputProjection=eye(currentCount);
        mappings(2).LinearFcn.Value=currentWeights(1:currentCount);
        mappings(2).LinearFcn.Free=[true true useVoltageCorrection];
        mappings(2).Offset.Value=currentWeights(end);
        mappings(2).Offset.Free=true;
        initial.OutputFcn=mappings;
        outputScales=std(outputs,0,1);
        assert(all(outputScales>0),'BoundedNlarx:Excitation','Both predicted outputs require measured variation.');
        options.Normalize=false;
        options.OutputWeight=diag(1./outputScales.^2);
        stages=[8 10 13 14];
        if useVoltageCorrection, stages=[stages angleCount]; end
        for lastFree=stages
            free=false(1,angleCount);free(4:lastFree)=true;
            if lastFree==10, weights(9:10)=weights(8)*weights(4:5); end
            mappings=initial.OutputFcn;
            mappings(1).LinearFcn.InputProjection=eye(angleCount);
            mappings(1).LinearFcn.Value=weights;
            mappings(1).LinearFcn.Free=free;
            mappings(1).Offset.Value=0;
            mappings(1).Offset.Free=false;
            initial.OutputFcn=mappings;
            initial=nlarx(data,initial,options);
            weights=initial.OutputFcn(1).LinearFcn.Value;
        end
        model=initial;
        modelData.InputOutputDelaySamples=delays;
        modelData.VoltageDependent=true;
        modelData.AdditionalVoltageCorrection=useVoltageCorrection;
        model.UserData=modelData;
        model.Notes={'Fixed motor-off kinematics, damping and gravity; calibrated thrust-weighted powered interactions.'; ...
            'Joint nonlinear angle/current model; calibrated command/voltage thrust and additional corrections use identified path delays.'};
        end

    end
end
