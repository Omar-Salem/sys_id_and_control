classdef AeropendulumModelBuilder
    methods (Static)
        function [input,readResponse,cleanup] = build_model(candidate,p,world,settings,targets,seed)
        assert(candidate.Available,'ControllerDesign:UnavailableCandidate','%s',candidate.Failure);
        assert(license('test','Simulink'),'ControllerDesign:MissingSimulink','Closed-loop simulation requires Simulink.');
        if candidate.Family=="nmpc"
            candidate.Specification.SimulationSolver= ...
                AeropendulumControllerCodeGenerator.simulation_solver(candidate,p);
        end
        previous=rng;
        rng(seed,'twister');
        countPerHold=max(2,round(settings.holdSeconds/p.SampleTimeSeconds));
        reference=reshape(repelem(targets(:),countPerHold),[],1); count=numel(reference);
        time=(0:count-1)'*p.SampleTimeSeconds;
        [~,name]=fileparts(tempname); model=['aeropendulum_' name];
        cleanup=onCleanup(@() cleanup_model(model,previous));
        new_system(model);
        workspace=get_param(model,'ModelWorkspace');
        assignin(workspace,'p',p); assignin(workspace,'candidate',candidate);
        assignin(workspace,'referenceInput',[time reference]);
        assignin(workspace,'noiseInput',[time settings.measurementNoiseRadians*randn(count,1)]);
        set_param(model,'Solver','ode45','SolverType','Variable-step','MaxStep',num2str(p.SensorSampleTimeSeconds,17), ...
            'RelTol','1e-7','AbsTol','1e-9','StopTime',num2str(time(end),17),'SignalLogging','off', ...
            'SaveTime','off','SaveOutput','off','ReturnWorkspaceOutputs','on','AlgebraicLoopMsg','error');
        add(model,'simulink/Sources/From Workspace','Reference','VariableName','referenceInput','Interpolate','off','OutputAfterFinalValue','Holding final value');
        add(model,'simulink/Sources/From Workspace','Noise','VariableName','noiseInput','Interpolate','off','OutputAfterFinalValue','Holding final value');
        add(model,'simulink/Math Operations/Sum','Measurement','Inputs','++');
        add(model,'simulink/Discrete/Zero-Order Hold','Filtered sample','SampleTime','p.SensorSampleTimeSeconds');
        add(model,'simulink/Discrete/Zero-Order Hold','Controller sample','SampleTime','p.SampleTimeSeconds');
        add(model,'simulink/Sinks/To Workspace','Sensor trace','VariableName','sensorTrace','SaveFormat','Array');
        add(model,'simulink/Logic and Bit Operations/Compare To Constant','Below bound','const','-p.MaximumOvershoot','relop','<');
        add(model,'simulink/Logic and Bit Operations/Compare To Constant','Above bound','const','p.MaximumAngle+p.MaximumOvershoot','relop','>');
        add(model,'simulink/Logic and Bit Operations/Logical Operator','Protection','Operator','OR','Inputs','3');
        add(model,'simulink/User-Defined Functions/Level-2 MATLAB S-Function','Controller', ...
            'FunctionName','aeropendulum_controller_block','Parameters','candidate,p');
        add(model,'simulink/Signal Routing/Demux','Signals','Outputs','9');
        add(model,'simulink/Sinks/To Workspace','Trace','VariableName','controllerTrace','SaveFormat','Array');
        add(model,'simulink/Logic and Bit Operations/Compare To Constant','Invalid','const','0','relop','==');
        add(model,'simulink/Sinks/Stop Simulation','Stop');
        add(model,'simulink/Math Operations/Bias','Input bias','Bias',num2str(world.InputBias,17));
        add(model,'simulink/Discontinuities/Saturation','ESC bounds','LowerLimit','0','UpperLimit','1');
        connect(model,'Reference/1','Controller/1'); connect(model,'Noise/1','Measurement/2');
        connect(model,'Measurement/1','Filtered sample/1'); connect(model,'Filtered sample/1','Controller sample/1');
        connect(model,'Controller sample/1','Controller/2'); connect(model,'Filtered sample/1','Sensor trace/1');
        connect(model,'Filtered sample/1','Below bound/1'); connect(model,'Filtered sample/1','Above bound/1');
        connect(model,'Below bound/1','Protection/2'); connect(model,'Above bound/1','Protection/3');
        connect(model,'Controller/1','Signals/1'); connect(model,'Controller/1','Trace/1');
        connect(model,'Signals/8','Invalid/1'); connect(model,'Invalid/1','Protection/1'); connect(model,'Protection/1','Stop/1');
        connect(model,'Signals/1','Input bias/1'); connect(model,'Input bias/1','ESC bounds/1');
        if isempty(world.Model)
            add_ode(model,world.Plant,count*p.SampleTimeSeconds,world.LoadAcceleration);
        else
            add_identified(model,world.Model,p);
        end
        input=Simulink.SimulationInput(model);
        readResponse=@(output) read_response(output,p,reference,time,countPerHold,world.Name);
        end
    end
end

function result = read_response(output,p,reference,time,countPerHold,scenario)
count=numel(reference);
trace=output.controllerTrace; sensor=output.sensorTrace;
used=size(trace,1); measured=trace(:,2); shaped=trace(:,4); command=trace(:,5);
completed=used==count && all(trace(:,8)==1) && ...
    all(isfinite(sensor) & sensor>=-p.MaximumOvershoot & sensor<=p.MaximumAngle+p.MaximumOvershoot);
failure="";
if ~completed
    reasons=["Simulation ended before all references completed","Nonfinite filtered measurement", ...
        "Filtered angle exceeded protection bounds","Reference outside configured angle range", ...
        "Nonlinear MPC solver failed or returned an infeasible move","Controller returned an invalid state or command"];
    failure=reasons(trace(end,9)+1);
    if any(sensor < -p.MaximumOvershoot | sensor>p.MaximumAngle+p.MaximumOvershoot)
        failure="Filtered angle exceeded protection bounds";
    end
end
steady=mod((0:count-1)',countPerHold)>=floor(.75*countPerHold);
metrics=controller_design.robustness.ControllerResponseMetrics.tracking( ...
    measured,reference(1:used),shaped,steady(1:used),completed,command,p.ActuatorSpanUs,trace(:,6),trace(:,7));
result=struct('Scenario',scenario,'Completed',completed,'Failure',failure, ...
    'WorstSettledErrorRadians',metrics.WorstSettledError,'MeanShapedTrackingErrorRadians',metrics.MeanShapedTrackingError, ...
    'MaximumAngleRadians',max(sensor),'MinimumAngleRadians',min(sensor), ...
    'CommandVariation',metrics.CommandVariation, ...
    'MaximumUpdateSeconds',metrics.MaximumUpdateSeconds,'SolverFailures',metrics.SolverFailures, ...
    'TimeSeconds',time(1:used),'FilteredAngleRadians',measured,'ReferenceRadians',reference(1:used), ...
    'ShapedReferenceRadians',shaped,'CommandUs',command,'SimulationEngine',"Simulink", ...
    'SensorTimeSeconds',(0:numel(sensor)-1)'*p.SensorSampleTimeSeconds,'FilteredSensorAngleRadians',sensor);
end

function add_ode(model,p,duration,loadAcceleration)
parameters=[p.Gravity;p.Damping;p.OnsetRatio;p.LinearRatio;p.QuadraticRatio;p.ActuatorTimeConstant];
plant=idnlgrey('aeropendulum_equilibrium_eom',[1 2 3],parameters,zeros(3,1),0);
plant.FileArgument={struct('MotorOffCommandUs',0,'CommandSpanUs',p.CommandSpanUs, ...
    'NormalizedDeadband',p.NormalizedDeadband,'Direction',1)};
workspace=get_param(model,'ModelWorkspace'); assignin(workspace,'odePlant',plant);
add(model,'simulink/Math Operations/Gain','Command units','Gain',num2str(p.ActuatorSpanUs,17));
if p.DelaySeconds>0
    add(model,'simulink/Continuous/Transport Delay','Command delay','DelayTime',num2str(p.DelaySeconds,17));
else
    add(model,'simulink/Math Operations/Gain','Command delay','Gain','1');
end
add(model,'simulink/Sources/Step','Load','Time',num2str(duration/2,17),'Before','0','After',num2str(loadAcceleration,17));
add(model,'simulink/Signal Routing/Vector Concatenate','Plant inputs','NumInputs','2');
add_block('slident/Models/Nonlinear Grey-Box Model',[model '/ODE plant'],'nlsys','odePlant','X0','zeros(3,1)');
connect(model,'ESC bounds/1','Command units/1'); connect(model,'Command units/1','Command delay/1');
connect(model,'Command delay/1','Plant inputs/1'); connect(model,'Load/1','Plant inputs/2');
connect(model,'Plant inputs/1','ODE plant/1'); connect(model,'ODE plant/1','Measurement/1');
end

function add_identified(model,identified,p)
assert(abs(identified.Ts-p.SensorSampleTimeSeconds)<1e-12,'ControllerDesign:ModelSampleTime', ...
    'Identified model and sensor sample times must match.');
delay=0;
if isa(identified,'idnlarx')
    [identified,delay]=factor_input_delay(identified);
end
workspace=get_param(model,'ModelWorkspace'); assignin(workspace,'identifiedPlant',identified);
if isa(identified,'idnlarx'), library='slident/Models/Nonlinear ARX Model';
elseif isa(identified,'idnlhw'), library='slident/Models/Hammerstein-Wiener Model';
else, library='slident/Models/Idmodel';
end
add(model,'simulink/Math Operations/Gain','Command units','Gain',num2str(p.ActuatorSpanUs,17));
add_block(library,[model '/Identified plant']);
% Model block parameters are configured below from their documented masks.
set_param([model '/Identified plant'],'sys','identifiedPlant');
if ~isa(identified,'idnlarx') && ~isa(identified,'idnlhw')
    set_param([model '/Identified plant'],'noi','off','IC','0');
end
add(model,'simulink/Math Operations/Gain','Elevation','Gain',num2str(p.Direction,17));
connect(model,'ESC bounds/1','Command units/1');
if delay>0
    add(model,'simulink/Discrete/Delay','Identified input delay','DelayLength',num2str(delay), ...
        'SampleTime',num2str(identified.Ts,17),'InitialCondition','0');
    connect(model,'Command units/1','Identified input delay/1');
    connect(model,'Identified input delay/1','Identified plant/1');
else
    connect(model,'Command units/1','Identified plant/1');
end
connect(model,'Identified plant/1','Elevation/1'); connect(model,'Elevation/1','Measurement/1');
end

function [model,delay] = factor_input_delay(model)
% Expose the model's existing input delay to Simulink's scheduler.
% Native regressor vector concatenation otherwise appears feedthrough.
regressors=model.Regressors;
delay=Inf;
for index=1:numel(regressors)
    inputs=ismember(regressors(index).Variables,model.InputName);
    for variable=find(inputs(:).')
        delay=min(delay,min(regressors(index).Lags{variable}));
    end
end
if ~isfinite(delay) || delay==0, delay=0; return; end
original=model;
for index=1:numel(regressors)
    inputs=ismember(regressors(index).Variables,model.InputName);
    lags=regressors(index).Lags;
    for variable=find(inputs(:).'), lags{variable}=lags{variable}-delay; end
    regressors(index).Lags=lags;
end
model.Regressors=regressors;
usage=model.RegressorUsage;
usage{:,:}=original.RegressorUsage{:,:};
model.RegressorUsage=usage;
model=setpvec(model,getpvec(original));
model.Normalization=original.Normalization;
end
function add(model,library,name,varargin)
add_block(library,[model '/' name],varargin{:});
end

function connect(model,source,destination)
add_line(model,source,destination,'autorouting','on');
end

function cleanup_model(model,previous)
if bdIsLoaded(model), close_system(model,0); end
rng(previous);
end
