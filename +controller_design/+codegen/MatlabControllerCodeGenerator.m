classdef MatlabControllerCodeGenerator
    % Export a fixed-size controller entry point as embedded C sources.
    methods (Static)
        function result = verify(entry,entryArguments,state,inputs,references,outputs,resetCommand,expectedStep,tolerance,fingerprint)
        validateattributes(references,{'numeric'},{'column','nonempty'});
        assert(isequal(size(references),size(outputs)), ...
            'ControllerCodegen:VerificationShape','Reference and output records must match.');
        folder=tempname; mkdir(folder);
        name='controller_verify_mex';
        cleanup=onCleanup(@() cleanup_verification(folder,name));
        codegen('-config:mex',entry,'-args',entryArguments,'-o',name,'-d',folder);
        addpath(folder);
        [off,actualState]=controller_verify_mex(state,0,0,true,inputs{:});
        assert(off==resetCommand && isequal(actualState,state), ...
            'ControllerCodegen:ResetMismatch','Generated reset must reproduce the MATLAB initial state.');
        expectedState=state;
        errors=zeros(size(references)); seconds=errors;
        for index=1:numel(references)
            started=tic;
            [actual,actualState]=controller_verify_mex(actualState,references(index),outputs(index),false,inputs{:});
            seconds(index)=toc(started);
            [expected,expectedState]=expectedStep(expectedState,references(index),outputs(index));
            errors(index)=abs(actual-expected);
        end
        result=struct('Passed',all(isfinite(errors) & errors<=tolerance),'Samples',numel(references), ...
            'MaximumAllowedCommandError',tolerance,'MaximumCommandError',max(errors), ...
            'MaximumHostUpdateSeconds',max(seconds),'MeanHostUpdateSeconds',mean(seconds), ...
            'Fingerprint',fingerprint,'TargetTimingVerified',false);
        end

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

function cleanup_verification(folder,name)
clear(name);
if contains(path,folder), rmpath(folder); end
if isfolder(folder), rmdir(folder,'s'); end
end
