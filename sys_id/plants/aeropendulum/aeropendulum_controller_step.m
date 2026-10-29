function [command,next] = aeropendulum_controller_step(state,target,measurement,reset,p,spec,isMpc)
%#codegen
% The ESP32 Wi-Fi library exports xswap; reserve it in every generated build.
coder.reservedName('xswap');
% MATLAB Coder requires a function entry point rather than a static method.
coder.cstructname(state,'AeropendulumControllerState');
if reset
    if isMpc
        next=AeropendulumController.initial_state(p,0,spec.InitialOnlineData);
    else
        next=AeropendulumController.initial_state(p,0);
    end
    command=p.ActuatorLowerUs;
else
    if isMpc
        [u,next]=AeropendulumController.nmpc_step(state,target,measurement,p,spec);
    else
        [u,next]=AeropendulumController.inverse_step(state,target,measurement,p,spec);
    end
    [command,next.LastInput]=AeropendulumController.quantize_command(u,state.LastInput,p,next.Valid);
end
coder.cstructname(next,'AeropendulumControllerState');
end
