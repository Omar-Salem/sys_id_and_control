function [command,next] = aeropendulum_controller_step(state,target,measurement,reset,p,spec,isMpc)
%#codegen
% The ESP32 Wi-Fi library exports xswap; reserve it in every generated build.
coder.reservedName('xswap');
% Stable firmware entry point; the controller update is shared with simulation.
coder.cstructname(state,'AeropendulumControllerState');
[command,next]=AeropendulumController.step(state,target,measurement,reset,p,spec,isMpc);
coder.cstructname(next,'AeropendulumControllerState');
end
