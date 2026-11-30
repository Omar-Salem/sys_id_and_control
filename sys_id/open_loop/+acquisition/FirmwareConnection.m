classdef FirmwareConnection < handle
    % Record actual TCP reads/writes for replay through the production stream loop.
    properties (Dependent)
        NumBytesAvailable
        Timeout
    end
    properties (Access=private)
        Client
        Clock
        Events = struct('Direction',{},'Bytes',{},'ElapsedSeconds',{})
    end
    methods
        function obj = FirmwareConnection(client)
        obj.Client = client;
        obj.Clock = tic;
        end
        function count = get.NumBytesAvailable(obj)
        count = obj.Client.NumBytesAvailable;
        end
        function seconds = get.Timeout(obj)
        seconds = obj.Client.Timeout;
        end
        function bytes = read(obj,count,precision)
        bytes = read(obj.Client,count,precision);
        obj.record("read",bytes);
        end
        function write(obj,bytes,precision)
        write(obj.Client,bytes,precision);
        obj.record("write",typecast(cast(bytes(:),precision),'uint8'));
        end
        function trace = snapshot(obj)
        trace = struct('Events',obj.Events,'DurationSeconds',toc(obj.Clock));
        end
        function save_capture(obj,path,expected)
        trace = obj.snapshot(); trace.ExpectedFirmware = expected;
        save(path,'trace');
        end
        function close(obj)
        obj.Client = [];
        end
    end
    methods (Access=private)
        function record(obj,direction,bytes)
        obj.Events(end+1) = struct('Direction',direction,'Bytes',uint8(bytes(:)), ...
            'ElapsedSeconds',toc(obj.Clock));
        end
    end
end
