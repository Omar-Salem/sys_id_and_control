classdef ControllerCodeGenerator
    methods (Static)
        function implementation = prepare_controller_data(candidate,p)
        implementation=struct('Candidate',candidate.Name,'Family',candidate.Family, ...
            'Plant',p,'Specification',candidate.Specification, ...
            'State',aeropendulum_control.Controller.initial_state(p,0), ...
            'Fingerprint',"");
        specification=candidate.Specification;
        if candidate.Family=="nmpc"
            implementation.Specification.SimulationSolver='';
            implementation.State=aeropendulum_control.Controller.initial_state(p,0,specification.InitialOnlineData);
            specification=rmfield(specification,{'CoreData','InitialOnlineData','SimulationSolver'});
        end
        files=[dir(which('aeropendulum_control.Controller')); ...
            dir(which('aeropendulum_control.ControllerTuner')); ...
            dir(which('aeropendulum_controller_step')); ...
            dir(mfilename('fullpath')+".m");dir(which('aeropendulum_equilibrium_eom'))];
        source=strings(numel(files),1);
        for index=1:numel(files)
            source(index)=string(fileread(fullfile(files(index).folder,files(index).name)));
        end
        identity=struct('Name',candidate.Name,'Family',candidate.Family, ...
            'Plant',p,'Specification',specification,'MatlabVersion',version,'Sources',source);
        hash=java.security.MessageDigest.getInstance('SHA-256');
        hash.update(unicode2native(jsonencode(identity),'UTF-8'));
        implementation.Fingerprint=string(lower(reshape(dec2hex(typecast(hash.digest(),'uint8'),2).',1,[])));
        end

        function name = simulation_solver(candidate,p)
        % Cache a native solver kernel across Simulink scenarios and worker jobs.
        implementation=aeropendulum_control.ControllerCodeGenerator.prepare_controller_data(candidate,p);
        name=['aeropendulum_mpc_' char(extractBefore(implementation.Fingerprint,25))];
        folder=fullfile(tempdir,name);
        if ~isfile(fullfile(folder,[name '.' mexext]))
            if ~isfolder(folder), mkdir(folder); end
            spec=candidate.Specification;
            codegen('-config:mex','nlmpcmoveCodeGeneration', ...
                '-args',{coder.Constant(spec.CoreData),zeros(4+p.DelayLength,1),0,spec.InitialOnlineData}, ...
                '-o',name,'-d',folder);
        end
        addpath(folder);
        end

        function result = build_verification(implementation,path)
        % Build the same controller sources in the results folder for target benchmarking.
        result=aeropendulum_control.ControllerCodeGenerator.build(implementation,path,false);
        end

        function result = stage_verification(cfg,implementation)
        % Compilable target sources with the actuator-enable gate disabled.
        path=fullfile(cfg.closedLoopMCUProject.path,'src','generated_controller');
        result=aeropendulum_control.ControllerCodeGenerator.build(implementation,path,false);
        result.DeploymentQualified=false;
        end

        function result = run(cfg,implementation,readiness)
        assert(readiness.ControllerIsDeploymentReady,'ControllerCodegen:DeploymentReadinessChecksFailed', ...
            'Nonlinear controller firmware generation requires passing deployment readiness.');
        path=fullfile(cfg.closedLoopMCUProject.path,'src','generated_controller');
        result=aeropendulum_control.ControllerCodeGenerator.build(implementation,path,true);
        end

        function result = verify(implementation,path,references,measurements)
        validateattributes(references,{'numeric'},{'column'});
        assert(isequal(size(references),size(measurements)), ...
            'ControllerCodegen:VerificationShape','Reference and measurement records must match.');
        folder=tempname; mkdir(folder);
        mexName='aeropendulum_controller_verify_mex';
        cleanup=onCleanup(@() cleanup_verification(folder,mexName));
        p=implementation.Plant; spec=implementation.Specification;
        entry=aeropendulum_control.ControllerCodeGenerator.entry(implementation);
        codegen('-config:mex',entry, ...
            '-args',{implementation.State,0,0,false,coder.Constant(p),coder.Constant(spec),coder.Constant(implementation.Family=="nmpc")}, ...
            '-o',mexName,'-d',folder);
        addpath(folder);
        [off,actualState]=feval(mexName,implementation.State,0,0,true,p,spec,implementation.Family=="nmpc");
        assert(off==p.ActuatorLowerUs && isequal(actualState,implementation.State), ...
            'ControllerCodegen:ResetMismatch','Generated reset must reproduce the MATLAB initial state.');
        expectedState=implementation.State;
        errors=zeros(size(references)); seconds=errors;
        for index=1:numel(references)
            measurement=p.Direction*measurements(index);
            started=tic;
            [actual,actualState]=feval(mexName,actualState,references(index),measurement,false,p,spec,implementation.Family=="nmpc");
            seconds(index)=toc(started);
            previous=expectedState.LastInput;
            if implementation.Family=="nmpc"
                [u,expectedState]=aeropendulum_control.Controller.nmpc_step(expectedState,references(index),measurement,p,spec);
            else
                [u,expectedState]=aeropendulum_control.Controller.inverse_step(expectedState,references(index),measurement,p,spec);
            end
            [expected,expectedState.LastInput]=aeropendulum_control.Controller.quantize_command(u,previous,p,expectedState.Valid);
            errors(index)=abs(actual-expected);
        end
        % A nonlinear solve can cross a rounding boundary across math backends.
        % Permit one ESC microsecond quantum; inverse dynamics stays exact.
        commandToleranceUs=double(implementation.Family=="nmpc");
        result=struct('Passed',all(errors<=commandToleranceUs),'Samples',numel(references), ...
            'MaximumAllowedCommandErrorUs',commandToleranceUs, ...
            'MaximumCommandErrorUs',max(errors),'MaximumHostUpdateSeconds',max(seconds), ...
            'MeanHostUpdateSeconds',mean(seconds),'Fingerprint',implementation.Fingerprint, ...
            'TargetTimingVerified',false);
        save(fullfile(path,'host_verification.mat'),'result');
        assert(result.Passed,'ControllerCodegen:ParityFailed', ...
            'Generated C and MATLAB commands differ by up to %.0f us.',result.MaximumCommandErrorUs);
        end
    end
    methods (Static, Access=private)
        function result = build(implementation,path,qualified)
        assert(~isempty(which('coder.config')) && license('test','MATLAB_Coder'),'ControllerCodegen:MissingMatlabCoder', ...
            'MATLAB Coder is required to generate nonlinear controller sources.');
        working=tempname; mkdir(working); cleanup=onCleanup(@() rmdir(working,'s'));
        build=coder.config('lib'); build.TargetLang='C';
        build.EnableDynamicMemoryAllocation=false;
        build.StackUsageMax=512;
        build.GenCodeOnly=true;
        build.HardwareImplementation.ProdHWDeviceType='Generic->32-bit Embedded Processor';
        build.HardwareImplementation.TargetHWDeviceType='Generic->32-bit Embedded Processor';
        p=implementation.Plant;
        entry=aeropendulum_control.ControllerCodeGenerator.entry(implementation);
        codegen('-config',build,entry, ...
            '-args',{implementation.State,0,0,false,coder.Constant(p),coder.Constant(implementation.Specification), ...
                coder.Constant(implementation.Family=="nmpc")},'-d',working);
        if isfolder(path), rmdir(path,'s'); end
        mkdir(path);
        files=[dir(fullfile(working,'*.c'));dir(fullfile(working,'*.h'))];
        for index=1:numel(files)
            copyfile(fullfile(files(index).folder,files(index).name),path);
        end
        copyfile(fullfile(matlabroot,'extern','include','tmwtypes.h'),path);
        header=['#pragma once' newline '#ifdef __cplusplus' newline 'extern "C" {' newline ...
            '#endif' newline 'void aeropendulum_controller_reset(double filtered_hanging_pitch_rad);' newline ...
            'double aeropendulum_controller_update(double reference_rad, double filtered_pitch_rad);' newline ...
            '#ifdef __cplusplus' newline '}' newline '#endif' newline];
        resetCall=[entry '(&state,0,0,true,&command,&next);state=next;']; updateCall=[entry '(&state,reference_rad,angle,false,&command,&next);'];
        source=sprintf(['#include "aeropendulum_controller.h"\n#include "%s.h"\n#include "%s_initialize.h"\n' ...
            'static AeropendulumControllerState state,next;\nstatic double baseline;\n' ...
            'void aeropendulum_controller_reset(double pitch){double command;%s_initialize();baseline=pitch;%s}\n' ...
            'double aeropendulum_controller_update(double reference_rad,double filtered_pitch_rad){\n' ...
            'double command;\n' ...
            'double angle=%.17g*(filtered_pitch_rad-baseline);\n%s\nstate=next;return command;}\n'], ...
            entry,entry,entry,resetCall,p.Direction,updateCall);
        aeropendulum_control.ControllerCodeGenerator.write_runtime_config(path,implementation,qualified);
        write_text(fullfile(path,'aeropendulum_controller.h'),header);
        write_text(fullfile(path,'aeropendulum_controller.c'),source);
        fingerprint=implementation.Fingerprint;
        save(fullfile(path,'controller_manifest.mat'),'implementation','fingerprint');
        result=struct('Path',path,'Fingerprint',implementation.Fingerprint,'Generated',true,'Backend',"matlab-coder");
        end

        function name = entry(implementation)
        assert(any(implementation.Family==["inverse-dynamics","nmpc"]), ...
            'ControllerCodegen:UnsupportedFamily','Unknown controller family.');
        name='aeropendulum_controller_step';
        end

        function write_runtime_config(path,implementation,qualified)
        p=implementation.Plant;
        text=sprintf(['#pragma once\n' ...
            '#define AEROPENDULUM_GENERATED_DIRECTION %.17g\n' ...
            '#define AEROPENDULUM_GENERATED_MAXIMUM_ANGLE_RAD %.17g\n' ...
            '#define AEROPENDULUM_GENERATED_MAXIMUM_OVERSHOOT_RAD %.17g\n' ...
            '#define AEROPENDULUM_GENERATED_CONTROL_PERIOD_US %u\n' ...
            '#define AEROPENDULUM_GENERATED_SENSOR_PERIOD_US %u\n' ...
            '#define AEROPENDULUM_GENERATED_LOWER_US %.17g\n' ...
            '#define AEROPENDULUM_GENERATED_UPPER_US %.17g\n' ...
            '#define AEROPENDULUM_GENERATED_DEADZONE_US %.17g\n' ...
            '#define AEROPENDULUM_GENERATED_DEPLOYMENT_QUALIFIED %d\n' ...
            '#define AEROPENDULUM_GENERATED_FINGERPRINT "%s"\n'], ...
            p.Direction,p.MaximumAngle,p.MaximumOvershoot, ...
            round(p.SampleTimeSeconds*1e6),round(p.SensorSampleTimeSeconds*1e6), ...
            p.ActuatorLowerUs,p.ActuatorLowerUs+p.ActuatorSpanUs, ...
            p.ActuatorLowerUs+p.NormalizedDeadband*p.CommandSpanUs, ...
            qualified,implementation.Fingerprint);
        write_text(fullfile(path,'aeropendulum_runtime_config.h'),text);
        end
    end
end

function write_text(path,value)
file=fopen(path,'w');
assert(file>=0,'ControllerCodegen:WriteFailed','Cannot write %s.',path);
cleanup=onCleanup(@() fclose(file));
fprintf(file,'%s',value);
end

function cleanup_verification(folder,name)
clear(name);
if contains(path,folder), rmpath(folder); end
if isfolder(folder), rmdir(folder,'s'); end
end
