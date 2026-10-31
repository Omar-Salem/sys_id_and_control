classdef FirmwareLog < handle
    properties (SetAccess=private)
        Path
    end
    properties (Access=private)
        Client
        File
    end
    methods
        function obj=FirmwareLog(mcu)
        obj.Client=tcpclient(char(mcu.host),mcu.port+1,'Timeout',mcu.timeoutSeconds);
        obj.Path=string(tempname)+"_firmware.log";
        [obj.File,message]=fopen(obj.Path,'w');
        assert(obj.File>=0,'SYSID:FirmwareLogFile','Could not open firmware log: %s',message);
        fprintf('Firmware Wi-Fi log: %s\n',obj.Path);
        configureCallback(obj.Client,'byte',1,@(~,~) obj.drain());
        end

        function close(obj)
        configureCallback(obj.Client,'off');
        obj.drain();
        fclose(obj.File);
        obj.Client=[];
        end
    end
    methods (Access=private)
        function drain(obj)
        count=obj.Client.NumBytesAvailable;
        if count==0, return; end
        bytes=read(obj.Client,count,'uint8');
        fwrite(obj.File,bytes,'uint8');
        fprintf('%s',char(bytes));
        end
    end
end
