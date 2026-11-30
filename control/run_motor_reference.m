function run = run_motor_reference(cfg, initialReference, callbacks, schemaId)
% CLQ1/v2 stream: same-tick filtered measurement, applied reference and PWM.
client = tcpclient(char(cfg.mcu.host), cfg.mcu.port, 'Timeout', cfg.mcu.timeoutSeconds);
request = [typecast(uint32(hex2dec('434C5131')),'uint8'), ...
    typecast(uint16([2 4]),'uint8'),typecast(uint32(0),'uint8'), ...
    typecast(uint32(hex2dec('01020304')),'uint8'),typecast(uint32(schemaId),'uint8'), ...
    typecast(single(initialReference),'uint8')];
write(client, request, 'uint8');
header = read_exactly(client,20,cfg.mcu.timeoutSeconds);
magic = typecast(header(1:4),'uint32');
version = typecast(header(5:6),'uint16');
bytes = typecast(header(7:8),'uint16');
endian = typecast(header(13:16),'uint32');
actualSchema = typecast(header(17:20),'uint32');
assert(magic==uint32(hex2dec('434C5231')) && version==2 && bytes==16 && ...
    endian==uint32(hex2dec('01020304')) && actualSchema==schemaId, ...
    'ClosedLoopClient:WrongFirmware','The MCU did not accept this plant''s closed-loop output contract.');
sampleBytes = double(bytes);
samples = zeros(4096,4); received = 0; plotted = 0;
lastReference = single(initialReference); lastData = tic;
stopReason = "User stopped";
while true
    drawnow;
    if callbacks.StopRequested(), break; end
    reference = single(callbacks.ReadReference());
    if ~isfinite(reference), error('ClosedLoopClient:InvalidReference','Reference must be finite.'); end
    try
        if reference ~= lastReference
            write(client,typecast(reference,'uint8'),'uint8');
            lastReference = reference;
        end
        count = floor(client.NumBytesAvailable/sampleBytes);
        if count>0
            packet = reshape(uint8(read(client,count*sampleBytes,'uint8')),sampleBytes,count);
            indices = received+(1:count);
            if indices(end)>size(samples,1), samples(2*indices(end),4)=0; end
            samples(indices,1)=double(typecast(reshape(packet(1:4,:),[],1),'uint32'));
            for channel=2:4
                rows=(channel-1)*4+(1:4);
                samples(indices,channel)=double(typecast(reshape(packet(rows,:),[],1),'single'));
            end
            received=received+count; lastData=tic;
            time=telemetry_time(samples(1:received,1));
            plotted=callbacks.Update(samples(1:received,2),time,samples(1:received,3),plotted);
        elseif toc(lastData)>cfg.mcu.timeoutSeconds
            stopReason="Telemetry timed out"; break;
        else
            pause(.002);
        end
    catch streamError
        stopReason=string(streamError.identifier)+": "+string(streamError.message); break;
    end
end
% Releasing this TCP connection disables the controller; reference zero is valid.
clear client
samples=samples(1:received,:);
run=struct('TimestampUs',uint32(samples(:,1)),'TimeSeconds',telemetry_time(samples(:,1)), ...
    'Measurement',samples(:,2),'Reference',samples(:,3),'PwmCommand',samples(:,4),'StopReason',stopReason);
end

function time=telemetry_time(timestamps)
if isempty(timestamps), time=zeros(0,1); return; end
time=[0;cumsum(mod(diff(timestamps),2^32))]*1e-6;
end

function bytes=read_exactly(client,count,timeout)
bytes=zeros(1,count,'uint8'); received=0; deadline=tic;
while received<count
    available=client.NumBytesAvailable;
    if available>0
        chunk=uint8(read(client,min(available,count-received),'uint8'));
        bytes(received+(1:numel(chunk)))=chunk;
        received=received+numel(chunk);
    elseif toc(deadline)>timeout
        error('ClosedLoopClient:ReadTimeout','Timed out reading the firmware response.');
    else
        pause(.005);
    end
end
end
