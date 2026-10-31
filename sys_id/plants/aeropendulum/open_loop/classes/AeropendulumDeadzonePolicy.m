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
        off=double(signals.ActuatorInput.lower_limit(cfg.actuators));
        lead=max(1,ceil(cfg.mcu.sampleRateHz/2));
        prime=min(numel(input),max([lead,protocol.initialCommandPrimeCount,protocol.preResponseCommandSampleCount]));
        next=prime+1;
        rejected=false;reason="";processed=0;
        raw=obj.ReadRun(cfg.mcu,protocol,input(1:prime),numel(input),lead, ...
            @command,@observe,@(~) off,name,@(~,~) [],CloseOnStop=true);
        saved=load(obj.CapturePath,'captures');
        captures=saved.captures;
        captures{end+1,1}=struct('RunName',name,'RawRun',raw,'BaselineRadians',baseline, ...
            'Rejected',rejected,'Reason',reason);
        save(obj.CapturePath,'captures','-append');
        assert(~rejected,'AeropendulumDeadzone:CaptureRejected','%s Evidence saved.',reason);
        acquisition.RunValidator.validate_acquisition(raw,input,protocol,cfg.mcu.sampleRateHz,name);
        normalized=raw;
        normalized.y(:,1)=double(signals.RunData.primary_output(raw))-baseline;
        normalized.BaselineRadians=baseline;

            function value=command(~)
                if rejected, value=off; return; end
                value=input(next);
                next=next+1;
            end
            function stop=observe(run)
                stop=false;n=numel(run.t);
                if n<=processed, return; end
                output=double(signals.RunData.primary_output(run));
                fresh=processed+1:n;
                if any(~isfinite(output(fresh)))
                    rejected=true;reason="Nonfinite filtered angle; motor-off";
                elseif any(abs(output(fresh)-baseline)>=deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees))
                    rejected=true;reason="Deadzone trial reached the experiment excursion ceiling; motor-off";
                end
                processed=n;
                % Drain the short queued lead and observe motor-off before closing.
                stop=rejected && double(run.u(end,1))==off;
            end
        end
    end
end
