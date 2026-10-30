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
[~,initial]=AeropendulumController.step([],0,0,true,p,candidate.Specification,candidate.Family=="nmpc");
data=struct('State',initial,'NextState',initial);
set_param(block.BlockHandle,'UserData',data);
end

function outputs(block)
data=get_param(block.BlockHandle,'UserData');
candidate=block.DialogPrm(1).Data; p=block.DialogPrm(2).Data;
reference=block.InputPort(1).Data; measurement=block.InputPort(2).Data;
started=tic;
[command,next,flag,reason]=AeropendulumController.step( ...
    data.State,reference,measurement,false,p,candidate.Specification,candidate.Family=="nmpc");
seconds=toc(started);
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
