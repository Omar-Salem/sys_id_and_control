classdef AeropendulumController
    methods (Static)
        function [command,next,flag,reason] = step(state,target,output,reset,p,spec,isMpc)
        flag=1; reason=0;
        if reset
            if isMpc
                next=AeropendulumController.initial_state(p,0,spec.InitialOnlineData);
            else
                next=AeropendulumController.initial_state(p,0);
            end
            command=p.ActuatorLowerUs;
            return
        end
        if isMpc
            [u,next,flag]=AeropendulumController.nmpc_step(state,target,output,p,spec);
        else
            [u,next]=AeropendulumController.inverse_step(state,target,output,p,spec);
        end
        if ~next.Valid || ~isfinite(u)
            next.Valid=false;
            if ~isfinite(output), reason=1;
            elseif output < -p.MaximumOvershoot || output>p.MaximumAngle+p.MaximumOvershoot, reason=2;
            elseif ~isfinite(target) || target<0 || target>p.MaximumAngle, reason=3;
            elseif flag<0, reason=4;
            else, reason=5;
            end
        end
        [command,next.LastInput]=AeropendulumController.quantize_command(u,state.LastInput,p,next.Valid);
        end

        function state = initial_state(p,angle,onlineData)
        arguments
            p struct
            angle (1,1) double
            onlineData = []
        end
        state=struct('Estimate',[angle;0;0;0],'Covariance',diag([.01 1 1 .1]), ...
            'InputHistory',zeros(p.DelayLength,1),'LastInput',0, ...
            'ReferenceAngle',angle,'ReferenceRate',0,'ReferenceAcceleration',0, ...
            'MpcData',onlineData,'Integral',0,'LastAcceleration',0,'Valid',true);
        end

        function next = predict(x,u,p)
        % Positive angle from hanging; command is a fraction of the ESC range.
        plant = x(1:4);
        history = x(5:end);
        if p.DelayWhole==0 && p.DelayFraction==0
            plant = advance(plant,u,p.SampleTimeSeconds,p);
        elseif p.DelayFraction>0
            plant = advance(plant,history(1),p.DelayFraction*p.SampleTimeSeconds,p);
            if p.DelayWhole==0, remaining=u; else, remaining=history(2); end
            plant = advance(plant,remaining,(1-p.DelayFraction)*p.SampleTimeSeconds,p);
        else
            plant = advance(plant,history(1),p.SampleTimeSeconds,p);
        end
        next = [plant;history(2:end);u];
        end

        function state = observe_reference(state,target,measurement,p)
        % This one filtered measurement supplies estimation and angle protection.
        if ~state.Valid || ~isfinite(target) || ~isfinite(measurement) || ...
                target<0 || target>p.MaximumAngle || ...
                measurement < -p.MaximumOvershoot || measurement>p.MaximumAngle+p.MaximumOvershoot
            state.Valid=false;
            state.LastInput=0;
            return
        end
        predicted=AeropendulumController.predict([state.Estimate;state.InputHistory],state.LastInput,p);
        observer=extendedKalmanFilter(@observer_transition,@observer_measurement,state.Estimate);
        observer.StateTransitionJacobianFcn=@observer_jacobian;
        observer.MeasurementJacobianFcn=@observer_measurement_jacobian;
        observer.StateCovariance=state.Covariance;
        observer.ProcessNoise=diag(p.ProcessNoise)*p.SampleTimeSeconds;
        observer.MeasurementNoise=p.MeasurementVariance;
        predict(observer,state.InputHistory,state.LastInput,p);
        [state.Estimate,state.Covariance]=correct(observer,measurement);
        state.InputHistory=predicted(5:end);
        [state.ReferenceAngle,state.ReferenceRate,state.ReferenceAcceleration]= ...
            AeropendulumController.reference_step(state.ReferenceAngle,state.ReferenceRate,target,p);
        end

        function [angle,rate,acceleration] = reference_step(angle,rate,target,p)
        [angle,rate,acceleration]=controller_design.ReferenceGovernor.step( ...
            angle,rate,target,p.SampleTimeSeconds,p.ReferenceRate,p.ReferenceAcceleration);
        end

        function u = invert_actuator(acceleration,p)
        ratio=acceleration/p.Gravity-p.OnsetRatio;
        if acceleration<=0, u=0; return; end
        if p.QuadraticRatio>eps
            effective=(-p.LinearRatio+sqrt(p.LinearRatio^2+4*p.QuadraticRatio*max(0,ratio)))/(2*p.QuadraticRatio);
        else
            effective=max(0,ratio)/max(p.LinearRatio,eps);
        end
        u=(p.NormalizedDeadband+effective)*p.CommandSpanUs/p.ActuatorSpanUs;
        % The model is powered strictly above the threshold. Ensure a positive
        % request survives integer-microsecond quantization on the active side.
        firstActiveUs=floor(p.ActuatorLowerUs+p.NormalizedDeadband*p.CommandSpanUs)+1;
        u=max(u,(firstActiveUs-p.ActuatorLowerUs)/p.ActuatorSpanUs);
        end

        function [command,u] = quantize_command(requested,last,p,valid)
        arguments
            requested
            last
            p struct
            valid (1,1) logical = true
        end
        if ~valid, command=p.ActuatorLowerUs; u=0; return; end
        low=p.ActuatorLowerUs;
        high=low+p.ActuatorSpanUs;
        previous=round(low+last*p.ActuatorSpanUs);
        step=floor(p.MaximumCommandChange*p.ActuatorSpanUs+1e-9);
        command=max(low,min(high,round(low+requested*p.ActuatorSpanUs)));
        command=max(previous-step,min(previous+step,command));
        u=(command-low)/p.ActuatorSpanUs;
        end

        function [u,state] = inverse_step(state,target,measurement,p,spec)
        state=AeropendulumController.observe_reference(state,target,measurement,p);
        if ~state.Valid, u=0; return; end
        % Hanging needs no holding thrust. Avoid exciting the finite thrust-onset
        % jump with observer noise once the governed reference has reached zero.
        if target==0 && state.ReferenceAngle==0 && state.ReferenceRate==0
            u=max(0,state.LastInput-p.MaximumCommandChange);
            state.Integral=0; state.LastAcceleration=0; state.LastInput=u;
            return
        end
        predicted=[state.Estimate;state.InputHistory];
        for index=1:ceil(p.DelaySeconds/p.SampleTimeSeconds)
            predicted=AeropendulumController.predict(predicted,state.LastInput,p);
        end
        x=predicted(1:4);
        r=max(0,min(p.MaximumAngle,state.ReferenceAngle+state.ReferenceRate*p.DelaySeconds));
        e=r-x(1);
        v=state.ReferenceAcceleration+2*spec.DampingRatio*spec.Bandwidth*(state.ReferenceRate-x(2))+ ...
            spec.Bandwidth^2*e+spec.IntegralGain*state.Integral;
        required=p.Gravity*sin(x(1))+p.Damping*x(2)-x(4)+v;
        required=required+p.Coulomb*tanh(x(2)/p.FrictionSpeedScale)+p.QuadraticDrag*x(2)*abs(x(2));
        lead=required+spec.LagCompensation*p.ActuatorTimeConstant*(required-state.LastAcceleration)/p.SampleTimeSeconds;
        requested=AeropendulumController.invert_actuator(lead,p);
        u=max(0,min(1,max(state.LastInput-p.MaximumCommandChange, ...
            min(state.LastInput+p.MaximumCommandChange,requested))));
        if abs(requested-u)<1e-12 || (requested-u)*e<0
            state.Integral=max(-spec.MaximumIntegral,min(spec.MaximumIntegral,state.Integral+e*p.SampleTimeSeconds));
        end
        state.LastAcceleration=required;
        state.LastInput=u;
        end

        function rate = mpc_state_rate(x,u,v)
        p=struct('Gravity',v(1),'Damping',v(2),'OnsetRatio',v(3),'LinearRatio',v(4), ...
            'QuadraticRatio',v(5),'ActuatorTimeConstant',v(6),'NormalizedDeadband',v(7), ...
            'CommandSpanUs',v(8),'ActuatorSpanUs',v(9),'SampleTimeSeconds',v(10), ...
            'SensorSampleTimeSeconds',v(11),'DelayWhole',v(12),'DelayFraction',v(13));
        p.Coulomb=v(14); p.QuadraticDrag=v(15); p.FrictionSpeedScale=v(16);
        % Native C/GMRES uses Euler integration and continuous-time costates.
        % This rate reconstructs the existing sampled predictor exactly at Ts.
        rate=(AeropendulumController.predict(x,u,p)-x)/p.SampleTimeSeconds;
        end

        function cost = mpc_cost(~,x,u,du,reference)
        violation=max(0,-x(1))^2+max(0,x(1)-reference(4))^2;
        cost=reference(5)*(x(1)-reference(1))^2+(x(2)-reference(2))^2+ ...
            .25*(u-reference(3))^2+2*du^2+1e4*violation;
        end

        function [gx,gu,gdu] = mpc_cost_jacobian(~,x,u,du,reference)
        gx=zeros(size(x));
        gx(1)=2*reference(5)*(x(1)-reference(1))+ ...
            2e4*(min(0,x(1))+max(0,x(1)-reference(4)));
        gx(2)=2*(x(2)-reference(2));
        gu=.5*(u-reference(3));
        gdu=4*du;
        end

        function [u,state,exitFlag] = nmpc_step(state,target,measurement,p,spec)
        state=AeropendulumController.observe_reference(state,target,measurement,p);
        exitFlag=-1; u=0;
        if ~state.Valid, return; end
        if target==0 && state.ReferenceAngle==0 && state.ReferenceRate==0
            u=max(0,state.LastInput-p.MaximumCommandChange);
            state.LastInput=u; exitFlag=1;
            state.MpcData=spec.InitialOnlineData;
            return
        end
        reference=state.ReferenceAngle; rate=state.ReferenceRate;
        equilibrium=max(0,min(1, ...
            AeropendulumController.invert_actuator(p.Gravity*sin(target),p)));
        preview=zeros(5*(spec.PredictionHorizon+1),1);
        for index=1:spec.PredictionHorizon+1
            preview((index-1)*5+(1:5))=[reference;rate;equilibrium;p.MaximumAngle;100];
            [reference,rate]=AeropendulumController.reference_step(reference,rate,target,p);
        end
        preview(end)=200;
        state.MpcData.StageParameter=preview;
        if coder.target('MATLAB') && ~isempty(spec.SimulationSolver)
            [requested,state.MpcData,info]=feval(spec.SimulationSolver,spec.CoreData, ...
                [state.Estimate;state.InputHistory],state.LastInput,state.MpcData);
        else
            [requested,state.MpcData,info]=nlmpcmoveCodeGeneration(spec.CoreData, ...
                [state.Estimate;state.InputHistory],state.LastInput,state.MpcData);
        end
        exitFlag=info.ExitFlag;
        if exitFlag<0 || ~isfinite(requested) || ~isfinite(info.Cost) || ...
                any(~isfinite(state.MpcData.InitialGuess))
            state.Valid=false; exitFlag=-1; return
        end
        u=max(0,min(1,max(state.LastInput-spec.MaximumCommandChange, ...
            min(state.LastInput+spec.MaximumCommandChange,requested))));
        % C/GMRES can leave a constraint residual at its iteration limit.
        % Project the move onto the same hard limits used by command quantization.
        if abs(u-requested)>1e-6, exitFlag=0; end
        state.LastInput=u;
        end


    end
end

function next = observer_transition(x,history,u,p)
predicted=AeropendulumController.predict([x;history],u,p);
next=predicted(1:4);
end

function jacobian = observer_jacobian(x,history,u,p)
% Preserve the existing discretized observer linearization during migration.
next=observer_transition(x,history,u,p);
damping=p.Damping;
damping=damping+p.Coulomb/p.FrictionSpeedScale*(1-tanh(next(2)/p.FrictionSpeedScale)^2)+2*p.QuadraticDrag*abs(next(2));
a=[0 1 0 0;-p.Gravity*cos(next(1)) -damping 1 1; ...
    0 0 -1/p.ActuatorTimeConstant 0;0 0 0 0];
jacobian=expm(a*p.SampleTimeSeconds);
end

function measurement = observer_measurement(x)
measurement=x(1);
end

function jacobian = observer_measurement_jacobian(~)
jacobian=[1 0 0 0];
end

function x = advance(x,u,duration,p)
count = max(1,ceil(duration/min(p.SensorSampleTimeSeconds,p.ActuatorTimeConstant/2)));
h = duration/count;
for index=1:count
    a=rhs(x,u,p); b=rhs(x+h*a/2,u,p);
    c=rhs(x+h*b/2,u,p); d=rhs(x+h*c,u,p);
    x=x+h*(a+2*b+2*c+d)/6;
end
end

function dx = rhs(x,u,p)
data=struct('MotorOffCommandUs',0,'CommandSpanUs',p.CommandSpanUs, ...
    'NormalizedDeadband',p.NormalizedDeadband,'Direction',1);
data.FrictionSpeedScale=p.FrictionSpeedScale;
[rate,~]=aeropendulum_equilibrium_eom(0,x(1:3),u*p.ActuatorSpanUs, ...
    p.Gravity,p.Damping,p.OnsetRatio,p.LinearRatio,p.QuadraticRatio,p.ActuatorTimeConstant,p.Coulomb,p.QuadraticDrag,{data});
dx=[rate+[0;x(4);0];0];
end
