classdef AeropendulumControllerCodeGenerator
    methods (Static)
        function result = generate_selected(result,cfg,outputDirectory)
        if isempty(result.Implementation), return; end
        cfg.controller=result.Settings;
        outputPath=fullfile(outputDirectory,'controller_design.mat');
        generator=AeropendulumControllerCodeGenerator;
        implementation=result.Implementation;
        if result.ControllerIsDeploymentReady
            try
                result.FirmwareCodegen=generator.run(cfg,implementation,result.DeploymentReadiness);
                result.Status="Generated";
            catch exception
                result.Status="Generation failed";
                result.ControllerIsDeploymentReady=false;
                result.Failure=string(exception.message);
            end
        else
            result.Status="Deployment blocked";
            if ismember('NumericalVerification',fieldnames(implementation)) && implementation.NumericalVerification.Passed
                result.FirmwareCodegen=generator.stage_verification(cfg,implementation);
                result.Status="Generated for verification";
                fprintf('Controller C generated for verification; actuator enable remains disabled.\n');
            end
            fprintf('Deployment blocked; controller evidence saved to %s.\n',outputPath);
        end
        save(outputPath,'result','-v7.3');
        end

        function implementation = prepare_controller_data(candidate,p)
        implementation=struct('Candidate',candidate.Name,'Family',candidate.Family, ...
            'Plant',p,'Specification',candidate.Specification, ...
            'State',AeropendulumController.initial_state(p,0), ...
            'Fingerprint',"");
        specification=candidate.Specification;
        if candidate.Family=="nmpc"
            implementation.Specification.SimulationSolver='';
            implementation.State=AeropendulumController.initial_state(p,0,specification.InitialOnlineData);
            specification=rmfield(specification,{'CoreData','InitialOnlineData','SimulationSolver'});
        end
        files=[dir(which('AeropendulumController')); ...
            dir(which('controller_design.ReferenceGovernor')); ...
            dir(which('AeropendulumControllerTuner')); ...
            dir(which('aeropendulum_controller_step')); ...
            dir(which('controller_design.codegen.MatlabControllerCodeGenerator')); ...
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
        implementation=AeropendulumControllerCodeGenerator.prepare_controller_data(candidate,p);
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
        result=AeropendulumControllerCodeGenerator.build(implementation,path,false);
        end

        function result = stage_verification(cfg,implementation)
        % Compilable target sources with the actuator-enable gate disabled.
        path=fullfile(cfg.closedLoopMCUProject.path,'src','generated_controller');
        result=AeropendulumControllerCodeGenerator.build(implementation,path,false);
        result.DeploymentQualified=false;
        end

        function result = run(cfg,implementation,readiness)
        assert(readiness.ControllerIsDeploymentReady,'ControllerCodegen:DeploymentReadinessChecksFailed', ...
            'Nonlinear controller firmware generation requires passing deployment readiness.');
        path=fullfile(cfg.closedLoopMCUProject.path,'src','generated_controller');
        result=AeropendulumControllerCodeGenerator.build(implementation,path,true);
        end

        function result = verify(implementation,path,references,measurements)
        p=implementation.Plant; spec=implementation.Specification;
        isMpc=implementation.Family=="nmpc";
        entry=AeropendulumControllerCodeGenerator.entry(implementation);
        entryArguments={implementation.State,0,0,false,coder.Constant(p),coder.Constant(spec),coder.Constant(isMpc)};
        expected=@(state,target,output) reference_command(state,target,output,p,spec,isMpc);
        result=controller_design.codegen.MatlabControllerCodeGenerator.verify( ...
            entry,entryArguments,implementation.State,{p,spec,isMpc},references, ...
            p.Direction*measurements,p.ActuatorLowerUs,expected,double(isMpc),implementation.Fingerprint);
        result.MaximumAllowedCommandErrorUs=result.MaximumAllowedCommandError;
        result.MaximumCommandErrorUs=result.MaximumCommandError;
        result=rmfield(result,{'MaximumAllowedCommandError','MaximumCommandError'});
        save(fullfile(path,'host_verification.mat'),'result');
        assert(result.Passed,'ControllerCodegen:ParityFailed', ...
            'Generated C and MATLAB commands differ by up to %.0f us.',result.MaximumCommandErrorUs);
        end
    end
    methods (Static, Access=private)
        function result = build(implementation,path,qualified)
        p=implementation.Plant;
        entry=AeropendulumControllerCodeGenerator.entry(implementation);
        entryArguments={implementation.State,0,0,false,coder.Constant(p), ...
            coder.Constant(implementation.Specification),coder.Constant(implementation.Family=="nmpc")};
        controller_design.codegen.MatlabControllerCodeGenerator.build(entry,entryArguments,path);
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
        AeropendulumControllerCodeGenerator.write_runtime_config(path,implementation,qualified);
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

function [command,state] = reference_command(state,target,output,p,spec,isMpc)
previous=state.LastInput;
if isMpc
    [u,state]=AeropendulumController.nmpc_step(state,target,output,p,spec);
else
    [u,state]=AeropendulumController.inverse_step(state,target,output,p,spec);
end
[command,state.LastInput]=AeropendulumController.quantize_command(u,previous,p,state.Valid);
end
