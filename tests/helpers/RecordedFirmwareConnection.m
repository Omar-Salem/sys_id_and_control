classdef RecordedFirmwareConnection < handle
    % Replays unchanged wire bytes and receive times from a real hardware run.
    properties (Dependent)
        NumBytesAvailable
    end
    properties (SetAccess=private)
        Timeout
        WrittenByteCount = 0
        Closed = false
    end
    properties (Access=private)
        Trace
        Index = 1
        Clock
    end
    methods
        function obj = RecordedFirmwareConnection(trace,timeout)
        assert(~isempty(trace.Events),'Replay:MissingCapture','A recorded hardware wire trace is required.');
        obj.Trace = trace;
        obj.Timeout = timeout;
        obj.Clock = tic;
        end
        function count = get.NumBytesAvailable(obj)
        assert(~obj.Closed,'Replay:ConnectionClosed','The production loop read after closing.');
        count = 0;
        if obj.Index<=numel(obj.Trace.Events)
            event = obj.Trace.Events(obj.Index);
            if event.Direction=="read" && toc(obj.Clock)>=event.ElapsedSeconds
                count = numel(event.Bytes);
            end
        end
        end
        function bytes = read(obj,count,precision)
        assert(string(precision)=="uint8",'Replay:Precision','Wire replay requires byte reads.');
        event = obj.Trace.Events(obj.Index);
        assert(event.Direction=="read" && count==numel(event.Bytes), ...
            'Replay:ReadDiverged','The production reader diverged from the recorded TCP read boundaries.');
        bytes = event.Bytes;
        obj.Index = obj.Index+1;
        end
        function write(obj,bytes,precision)
        assert(~obj.Closed,'Replay:ConnectionClosed','The production loop wrote after closing.');
        assert(obj.Index<=numel(obj.Trace.Events),'Replay:UnexpectedWrite','No recorded hardware write remains.');
        event = obj.Trace.Events(obj.Index);
        payload = typecast(cast(bytes(:),precision),'uint8');
        assert(event.Direction=="write" && isequal(payload(:),event.Bytes), ...
            'Replay:WriteDiverged','The production command stream diverged from the actual recorded commands.');
        obj.WrittenByteCount = obj.WrittenByteCount+numel(payload);
        obj.Index = obj.Index+1;
        end
        function trace = snapshot(obj)
        trace = struct('Events',obj.Trace.Events(1:obj.Index-1),'DurationSeconds',toc(obj.Clock));
        end
        function close(obj)
        obj.Closed = true;
        end
        function assert_consumed(obj)
        assert(obj.Index==numel(obj.Trace.Events)+1,'Replay:Incomplete','The production loop did not consume the full recorded exchange.');
        end
    end
end
