function tests=test_wifi_firmware_log
tests=functiontests(localfunctions);
end

function testNetworkMessagesArePersistedWithoutConsoleEcho(testCase)
server=java.net.ServerSocket(0);
serverCleanup=onCleanup(@() server.close());
mcu=struct('host','127.0.0.1','port',double(server.getLocalPort())-1,'timeoutSeconds',2);
log=[];
startupConsole=evalc('log=acquisition.FirmwareLog(mcu);');
verifyEmpty(testCase,startupConsole);
peer=server.accept();
peerCleanup=onCleanup(@() peer.close());
stream=peer.getOutputStream();
path=log.Path;
cleanup=onCleanup(@() delete(path));
message=uint8(sprintf('[SYSID] START expected=48400\n[SYSID] ABORT motor-off\n[SYSID] transport abort: TCP client disconnected\n'));
console=evalc('send_messages();');
verifyFalse(testCase,contains(console,'[SYSID]'));
verifyEqual(testCase,fileread(path),char(message));

    function send_messages()
        stream.write(typecast(message(1:17),'int8'));
        stream.flush();
        pause(.05);
        stream.write(typecast(message(18:end),'int8'));
        stream.flush();
        pause(.05);
        log.close();
    end

end

function testFailedLogConnectionDoesNotOpenTimedAcquisitionSocket(testCase)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
server=java.net.ServerSocket(0);
cleanup=onCleanup(@() server.close());
server.setSoTimeout(100);
mcu=struct('host','127.0.0.1','port',double(server.getLocalPort()),'timeoutSeconds',.1);
input=repmat(signals.ActuatorInput.lower_limit(cfg.actuators),400,1);
readers={@() acquisition.Firmware.read_hardware_run(mcu,protocol,input,'startup test'), ...
    @() acquisition.Firmware.read_interactive_hardware_run(mcu,protocol,input(1),400,128, ...
        @(~) input(1),@(~) false,@(~) input(1),'startup test')};
for index=1:numel(readers)
    failed=false;
    try
        readers{index}();
    catch connectionError
        verifyTrue(testCase,contains(lower(connectionError.message),'connect'),connectionError.message);
        failed=true;
    end
    verifyTrue(testCase,failed,'The absent log listener must reject startup.');
    accepted=false;
    try
        peer=server.accept();
        peer.close();
        accepted=true;
    catch timeout
        verifyTrue(testCase,contains(timeout.message,'timed out'));
    end
    verifyFalse(testCase,accepted,'Log startup must finish before opening the timed acquisition socket.');
end
end
