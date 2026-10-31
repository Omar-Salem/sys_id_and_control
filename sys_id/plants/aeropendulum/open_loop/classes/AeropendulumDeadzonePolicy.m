classdef AeropendulumDeadzonePolicy < DeadzonePolicy
    % Shared DC search/repeats; ESC-only bounds and filtered-angle supervision.
    properties (Access=private)
        QuietCommand
        MaximumCommand
        CapturePath
        Guard
        ReadRun
    end
    methods
        function obj=AeropendulumDeadzonePolicy(preliminary,maximumCommand,path,guard,readRun)
        obj.QuietCommand=preliminary.LowerBoundUs;
        obj.MaximumCommand=maximumCommand;
        obj.CapturePath=path;
        obj.Guard=guard;
        obj.ReadRun=readRun;
        end

        function profile=discovery_profile(obj,cfg)
        off=double(signals.ActuatorInput.lower_limit(cfg.actuators));
        step=AeropendulumEquilibriumMap.settings().commandStepUs;
        lower=max(off+step,obj.QuietCommand-obj.ConfirmationCount*step);
        levels=unique(signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
            [off; (lower:step:obj.MaximumCommand)';obj.MaximumCommand]),'stable');
        assert(numel(levels)>obj.ConfirmationCount && all(diff(double(levels))>0), ...
            'AeropendulumDeadzone:CommandRange','Mapped safe range must contain confirming command levels.');
        profile=struct('Sweeps',struct('Name',"ESC lift",'InputLevels',levels), ...
            'CommandStepDescription',sprintf('%.0f us around the preliminary onset bracket',step), ...
            'RepeatCount',obj.RepeatCount,'ConfirmationCount',obj.ConfirmationCount, ...
            'RequireBreakawayAboveHold',false);
        end

        function handle_result(obj,~,result)
        save(obj.CapturePath,'result','-append');
        assert(result.Summary.IsComplete,'AeropendulumDeadzone:Incomplete', ...
            'Every repeated sweep must resolve ascending onset and descending hold/dropout. Evidence saved.');
        fprintf('Repeated filtered arm-response thresholds complete; these do not measure rotor spin onset.\n');
        end

        function normalized=acquire(obj,cfg,protocol,input,name)
        baseline=obj.Guard.wait(cfg,protocol);
        [raw,status]=AeropendulumEquilibriumAcquisition.capture_sequence( ...
            cfg,protocol,input,name,baseline,obj.ReadRun);
        saved=load(obj.CapturePath,'captures');
        captures=saved.captures;
        captures{end+1,1}=struct('RunName',name,'RawRun',raw,'BaselineRadians',baseline, ...
            'Rejected',status.Rejected,'Reason',status.Reason);
        save(obj.CapturePath,'captures','-append');
        assert(~status.Rejected,'AeropendulumDeadzone:CaptureRejected','%s Evidence saved.',status.Reason);
        acquisition.RunValidator.validate_acquisition(raw,input,protocol,cfg.mcu.sampleRateHz,name);
        normalized=raw;
        normalized.y(:,1)=double(signals.RunData.primary_output(raw))-baseline;
        normalized.BaselineRadians=baseline;

        end
    end
end
