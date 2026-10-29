classdef MatlabControllerCodeGenerator
    % Export a fixed-size controller entry point as embedded C sources.
    methods (Static)
        function build(entry,entryArguments,path)
        assert(~isempty(which('coder.config')) && license('test','MATLAB_Coder'), ...
            'ControllerCodegen:MissingMatlabCoder','MATLAB Coder is required to generate controller sources.');
        working=tempname; mkdir(working); cleanup=onCleanup(@() rmdir(working,'s'));
        build=coder.config('lib'); build.TargetLang='C';
        build.EnableDynamicMemoryAllocation=false;
        build.StackUsageMax=512;
        build.GenCodeOnly=true;
        build.HardwareImplementation.ProdHWDeviceType='Generic->32-bit Embedded Processor';
        build.HardwareImplementation.TargetHWDeviceType='Generic->32-bit Embedded Processor';
        codegen('-config',build,entry,'-args',entryArguments,'-d',working);
        if isfolder(path), rmdir(path,'s'); end
        mkdir(path);
        files=[dir(fullfile(working,'*.c'));dir(fullfile(working,'*.h'))];
        for index=1:numel(files)
            copyfile(fullfile(files(index).folder,files(index).name),path);
        end
        copyfile(fullfile(matlabroot,'extern','include','tmwtypes.h'),path);
        end
    end
end
