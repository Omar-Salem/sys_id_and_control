function aeropendulum_controller_block(block)
% Simulation adapter: Simulink schedules the same controller used for codegen.
block.NumDialogPrms=2;
block.NumInputPorts=2;
block.NumOutputPorts=1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
for index=1:2
    block.InputPort(index).Dimensions=1;
    block.InputPort(index).DirectFeedthrough=true;
end
block.OutputPort(1).Dimensions=9;
block.SampleTimes=[block.DialogPrm(2).Data.SampleTimeSeconds 0];
block.SimStateCompliance='DisallowSimState';
block.RegBlockMethod('Start',@start);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end

function start(block)
p=block.DialogPrm(2).Data;
candidate=block.DialogPrm(1).Data;
if candidate.Family=="nmpc"
    initial=aeropendulum_control.Controller.initial_state(p,0,candidate.Specification.InitialOnlineData);
else
    initial=aeropendulum_control.Controller.initial_state(p,0);
end
data=struct('State',initial,'NextState',initial);
set_param(block.BlockHandle,'UserData',data);
end

function outputs(block)
data=get_param(block.BlockHandle,'UserData');
candidate=block.DialogPrm(1).Data; p=block.DialogPrm(2).Data;
reference=block.InputPort(1).Data; measurement=block.InputPort(2).Data;
previous=data.State.LastInput; flag=1; started=tic;
if candidate.Family=="nmpc"
    [u,next,flag]=aeropendulum_control.Controller.nmpc_step(data.State,reference,measurement,p,candidate.Specification);
else
    [u,next]=aeropendulum_control.Controller.inverse_step(data.State,reference,measurement,p,candidate.Specification);
end
seconds=toc(started);
[command,next.LastInput]=aeropendulum_control.Controller.quantize_command(u,previous,p,next.Valid);
reason=0;
if ~next.Valid || ~isfinite(u)
    if ~isfinite(measurement), reason=1;
    elseif measurement < -p.MaximumOvershoot || measurement>p.MaximumAngle+p.MaximumOvershoot, reason=2;
    elseif ~isfinite(reference) || reference<0 || reference>p.MaximumAngle, reason=3;
    elseif flag<0, reason=4;
    else, reason=5;
    end
end
block.OutputPort(1).Data=[next.LastInput;measurement;reference;next.ReferenceAngle; ...
    command;seconds;double(flag<0);double(reason==0);reason];
data.NextState=next;
set_param(block.BlockHandle,'UserData',data);
end

function update(block)
data=get_param(block.BlockHandle,'UserData');
data.State=data.NextState;
set_param(block.BlockHandle,'UserData',data);
end
