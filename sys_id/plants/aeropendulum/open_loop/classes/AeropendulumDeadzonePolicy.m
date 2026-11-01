classdef AeropendulumDeadzonePolicy < DeadzonePolicy & handle
    % Shared DC search/repeats; ESC-only bounds and filtered-angle supervision.
    properties (Access=private)
        StepAttempts
        CapturePath
        Guard
        ReadRun
        ReuseBaseline = false
    end
    methods
        function obj=AeropendulumDeadzonePolicy(stepDataset,path,guard,readRun)
        obj.StepAttempts=stepDataset.DiscoveryAttempts;
        obj.CapturePath=path;
        obj.Guard=guard;
        obj.ReadRun=readRun;
        end

        function profile=discovery_profile(obj,cfg)
        off=double(signals.ActuatorInput.lower_limit(cfg.actuators));
        maximum=double(signals.ActuatorInput.upper_limit(cfg.actuators));
        step=AeropendulumEquilibriumMap.settings().commandStepUs;
        quietCommand=off;
        for index=1:numel(obj.StepAttempts)
            attempt=obj.StepAttempts{index};
            if attempt.NoMovement
                quietCommand=max(quietCommand,attempt.StepCommandUs);
            end
        end
        lower=max(off+step,quietCommand-(obj.ConfirmationCount-1)*step);
        levels=unique(signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
            [off; (lower:step:maximum)';maximum]),'stable');
        assert(numel(levels)>obj.ConfirmationCount && all(diff(double(levels))>0), ...
            'AeropendulumDeadzone:CommandRange','Configured actuator range must contain confirming command levels.');
        profile=struct('Sweeps',struct('Name',"ESC lift",'InputLevels',levels), ...
            'CommandStepDescription',sprintf('%.0f us within configured actuator bounds',step), ...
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
        if obj.ReuseBaseline
            baseline=obj.Guard.BaselineOutput;
        else
            baseline=obj.Guard.wait(cfg,protocol);
        end
        obj.ReuseBaseline=false;
        [raw,status]=AeropendulumEquilibriumAcquisition.capture_sequence( ...
            cfg,protocol,input,name,baseline,obj.ReadRun);
        saved=load(obj.CapturePath,'captures');
        captures=saved.captures;
        captures{end+1,1}=struct('RunName',name,'RawRun',raw,'BaselineRadians',baseline, ...
            'Rejected',status.Rejected,'Reason',status.Reason);
        save(obj.CapturePath,'captures','-append');
        assert(~status.Rejected,'AeropendulumDeadzone:CaptureRejected','%s Evidence saved.',status.Reason);
        acquisition.RunValidator.validate_acquisition(raw,input,protocol,cfg.mcu.sampleRateHz,name);
        output=double(signals.RunData.primary_output(raw));
        count=round(AeropendulumBaselineGuard.ObservationSeconds*cfg.mcu.sampleRateHz);
        tolerance=deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees);
        obj.ReuseBaseline=numel(output)>=count;
        for first=1:count:numel(output)
            window=output(first:min(first+count-1,numel(output)));
            [~,~,stable,atBaseline]=AeropendulumBaselineGuard.rest_status(window,baseline,tolerance);
            obj.ReuseBaseline=obj.ReuseBaseline && stable && atBaseline;
        end
        normalized=raw;
        normalized.y(:,1)=double(signals.RunData.primary_output(raw))-baseline;
        normalized.BaselineRadians=baseline;

        end
    end
end
