classdef ThrustStandClient < handle
    % One connection carries ESC acknowledgements and sampled electrical telemetry.
    properties (Access=private)
        Client
        Started
        TimeoutSeconds
        MinimumCommand
        Chunks = {}
        Acknowledgements = 0
        Accepted = false
        Failure = []
    end
    properties (Constant, Access=private)
        FrameBytes = 15 % uint8 type, uint32 timestamp, uint16 command, two singles
    end
    methods
        function obj = ThrustStandClient(mcu,lower,upper)
        obj.Started=tic;
        obj.TimeoutSeconds=mcu.timeoutSeconds;
        obj.MinimumCommand=lower;
        obj.Client=tcpclient(char(mcu.host),mcu.port, ...
            Timeout=mcu.timeoutSeconds,ByteOrder="little-endian");
        try
            write(obj.Client,uint8('TSC4'),"uint8");
            response=uint8(read(obj.Client,12,"uint8"));
            assert(numel(response)==12 && isequal(response(1:4),uint8('TSA4')), ...
                'SYSID:ThrustStandHandshakeFailed', ...
                'Expected TSA4 streaming firmware. Upload the current thrust-stand firmware.');
            limits=double(typecast(response(5:8),'uint16'));
            rate=double(typecast(response(9:12),'uint32'));
            assert(isequal(limits,[lower upper]) && rate==mcu.sampleRateHz, ...
                'SYSID:ThrustStandConfigMismatch', ...
                'Firmware ESC limits or sampling rate differ from the plant configuration.');
            configureCallback(obj.Client,"byte",obj.FrameBytes,@(~,~) obj.receive());
        catch failure
            delete(obj.Client);
            rethrow(failure);
        end
        end

        function setCommand(obj,command)
        obj.checkFailure();
        previous=obj.Acknowledgements;
        write(obj.Client,uint16(command),"uint16");
        started=tic;
        while obj.Acknowledgements==previous
            obj.checkFailure();
            assert(toc(started)<=obj.TimeoutSeconds,'SYSID:ThrustStandCommandTimeout', ...
                'Timed out waiting for the ESC command acknowledgement.');
            pause(0.005);
        end
        assert(obj.Accepted,'SYSID:ThrustStandCommandRejected', ...
            'The thrust stand rejected the %.0f us ESC command.',command);
        end

        function seconds = readingTime(obj)
        drawnow;
        obj.checkFailure();
        assert(~isempty(obj.Chunks),'ThrustMap:MissingElectricalCapture', ...
            'No recorded INA226 telemetry was received.');
        latest=obj.Chunks{end};
        assert(obj.elapsed()-latest(end,5)<=obj.TimeoutSeconds, ...
            'ThrustMap:StaleElectricalCapture','INA226 telemetry stopped during the scale reading.');
        seconds=obj.elapsed();
        end

        function seconds = elapsed(obj)
        seconds=toc(obj.Started);
        end

        function telemetry = readTelemetry(obj)
        if isempty(obj.Chunks)
            values=zeros(0,5);
        else
            values=vertcat(obj.Chunks{:});
        end
        % Unwrap the MCU's uint32 microsecond counter, relative to its first sample.
        timeSeconds=[0;cumsum(mod(diff(values(:,1)),2^32))/signals.RunData.MicrosecondsPerSecond];
        if isempty(values), timeSeconds=zeros(0,1); end
        telemetry=table(timeSeconds,values(:,1),values(:,2),values(:,3),values(:,4),values(:,5), ...
            'VariableNames',{'TimeSeconds','TimestampUs','EscPulseWidthUs', ...
            'BusVoltageVolts','CurrentMilliamps','ReceivedAtSeconds'});
        end

        function close(obj)
        if ~isvalid(obj.Client), return; end
        try
            obj.setCommand(obj.MinimumCommand);
        catch failure
            warning('SYSID:ThrustStandStopCommandFailed','%s',failure.message);
        end
        configureCallback(obj.Client,"off");
        delete(obj.Client);
        end
    end
    methods (Access=private)
        function receive(obj)
        try
            count=floor(obj.Client.NumBytesAvailable/obj.FrameBytes);
            if count==0, return; end
            bytes=reshape(uint8(read(obj.Client,count*obj.FrameBytes,"uint8")),obj.FrameBytes,count);
            types=bytes(1,:);
            assert(all(types<=2),'SYSID:ThrustStandInvalidFrame','Invalid thrust-stand frame type.');
            sampleBytes=bytes(2:end,types==0);
            if ~isempty(sampleBytes)
                timestamps=double(typecast(reshape(sampleBytes(1:4,:),1,[]),'uint32')).';
                commands=double(typecast(reshape(sampleBytes(5:6,:),1,[]),'uint16')).';
                outputs=reshape(double(typecast(reshape(sampleBytes(7:14,:),1,[]),'single')),2,[]).';
                assert(all(isfinite(outputs),'all'),'SYSID:ThrustStandInvalidMeasurements', ...
                    'Nonfinite bus voltage or current received from INA226.');
                received=repmat(obj.elapsed(),size(outputs,1),1);
                obj.Chunks{end+1,1}=[timestamps,commands,outputs,received];
            end
            acknowledgements=types(types~=0);
            if ~isempty(acknowledgements)
                obj.Acknowledgements=obj.Acknowledgements+numel(acknowledgements);
                obj.Accepted=acknowledgements(end)==1;
            end
        catch failure
            obj.Failure=failure;
            configureCallback(obj.Client,"off");
            delete(obj.Client); % Disconnect makes the firmware stop the ESC.
        end
        end

        function checkFailure(obj)
        if ~isempty(obj.Failure), rethrow(obj.Failure); end
        end
    end
end
