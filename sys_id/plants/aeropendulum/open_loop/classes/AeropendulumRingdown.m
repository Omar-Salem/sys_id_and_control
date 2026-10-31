classdef AeropendulumRingdown < handle
    % Guided manual releases; every command is motor-off, every decision filtered.
    properties (Constant)
        BaselineSeconds = 2
        MinimumPositivePeaks = 3
        MinimumNegativePeaks = 2
    end
    properties (SetAccess=private)
        Plan
        Phase = "Baseline"
        Reason = "Leave hanging, hands off, until the baseline is ready."
        BaselineRadians = NaN
        NoiseSigmaRadians = NaN
        CueIndex = NaN
        ReleaseIndex = NaN
        AngleRadians = NaN
        RateRadiansPerSecond = NaN
    end
    properties (Access=private)
        ProcessedCount = 0
        PhaseStartSeconds = 0
        HeldAngleRadians = NaN
        MovementNoiseRatio
    end
    methods
        function obj = AeropendulumRingdown(cfg,dynamics,targetDegrees)
        validateattributes(targetDegrees,{'numeric'},{'scalar','positive','finite'});
        frequency=dynamics.NaturalFrequencyRadPerSecond;
        damping=dynamics.DampingRatio;
        validateattributes(frequency,{'numeric'},{'scalar','positive','finite'});
        validateattributes(damping,{'numeric'},{'scalar','>',0,'<',1,'finite'});
        validateattributes(cfg.mcu.sampleRateHz,{'numeric'},{'scalar','positive','finite'});
        validateattributes(dynamics.SettlingTime,{'numeric'},{'scalar','nonnegative','finite'});
        band=deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees);
        validateattributes(band,{'numeric'},{'scalar','positive','finite'});
        cycle=2*pi/(frequency*sqrt(1-damping^2));
        % Wait until the predicted envelope fits inside the rest span, then
        % retain a full cycle to check actual hanging return independently.
        decay=max([dynamics.SettlingTime,obj.MinimumPositivePeaks*cycle, ...
            log(2*deg2rad(targetDegrees)/band)/(damping*frequency)+cycle]);
        setup=cfg.validation.movementDiscovery.maximumRestWaitSeconds;
        validateattributes(setup,{'numeric'},{'scalar','finite','>=',obj.BaselineSeconds});
        obj.Plan=struct('TargetDegrees',targetDegrees,'BandRadians',band, ...
            'CycleSeconds',cycle,'DecaySeconds',decay,'MaximumSetupSeconds',setup, ...
            'SampleRateHz',cfg.mcu.sampleRateHz,'GravitySeed',frequency^2, ...
            'MotorOff',double(signals.ActuatorInput.lower_limit(cfg.actuators)), ...
            'MaximumSampleCount',ceil((3*setup+decay+obj.BaselineSeconds)*cfg.mcu.sampleRateHz));
        obj.MovementNoiseRatio=cfg.validation.movementDiscovery.minimumResponseToNoiseRatio;
        end

        function stop = observe(obj,run)
        stop=ismember(obj.Phase,["Complete","Rejected","Cancelled"]);
        n=numel(run.t);
        if stop || n<=obj.ProcessedCount, return; end
        time=signals.RunData.elapsed_time_seconds(run.t);
        filtered=unwrap(double(signals.RunData.primary_output(run)));
        fresh=obj.ProcessedCount+1:n;
        obj.ProcessedCount=n;
        if any(~isfinite(filtered(fresh))) || any(~isfinite(time(fresh))) || ...
                any(double(run.u(fresh,:))~=obj.Plan.MotorOff,'all') || ...
                any(diff(time)<=0)
            obj.reject("Invalid filtered measurement, timestamp or motor-off command echo.");
            stop=true; return
        end
        if isfinite(obj.BaselineRadians)
            angle=obj.BaselineRadians-filtered;
            obj.AngleRadians=angle(end);
            window=find(time>=time(end)-obj.Plan.CycleSeconds);
            if numel(window)>=3
                line=polyfit(time(window)-time(end),angle(window),1);
                obj.RateRadiansPerSecond=line(1);
            end
        end
        switch obj.Phase
            case "Baseline"
                if time(end)>=obj.BaselineSeconds
                    values=filtered(time>=time(end)-obj.BaselineSeconds);
                    if diff(prctile(values,[5 95]))<=obj.Plan.BandRadians
                        obj.BaselineRadians=median(values);
                        obj.NoiseSigmaRadians=1.4826*mad(values,1);
                        obj.AngleRadians=0;
                        obj.RateRadiansPerSecond=0;
                        obj.Phase="Position";
                        obj.PhaseStartSeconds=time(end);
                        obj.Reason="Raise or lower gently into the target band, then hold still.";
                    end
                end
            case "Position"
                if time(end)-obj.PhaseStartSeconds>=obj.Plan.CycleSeconds && ...
                        all(abs(angle(window)-deg2rad(obj.Plan.TargetDegrees))<=obj.Plan.BandRadians) && ...
                        range(angle(window))<=obj.Plan.BandRadians && ...
                        abs(obj.RateRadiansPerSecond)*obj.Plan.CycleSeconds<=obj.Plan.BandRadians
                    obj.HeldAngleRadians=median(angle(window));
                    obj.CueIndex=n;
                    obj.Phase="Release";
                    obj.PhaseStartSeconds=time(end);
                    obj.Reason="RELEASE NOW — let go gently; do not push.";
                end
            case "Release"
                if any(angle(fresh)>obj.HeldAngleRadians+obj.Plan.BandRadians)
                    obj.reject("Outward movement after the cue; repeat without pushing.");
                elseif angle(end)<obj.HeldAngleRadians-obj.Plan.BandRadians
                    indices=obj.CueIndex:n;
                    resolution=max(obj.MovementNoiseRatio*obj.NoiseSigmaRadians,sqrt(eps));
                    lastHeld=find(angle(indices)>=max(angle(indices))-resolution,1,'last');
                    obj.ReleaseIndex=indices(lastHeld);
                    obj.Phase="Decay";
                    obj.Reason="Release detected. Leave the pendulum untouched.";
                end
            case "Decay"
                if time(end)-time(obj.ReleaseIndex)>=obj.Plan.DecaySeconds
                    obj.Phase="Complete";
                    obj.Reason="Capture complete; checking release quality.";
                end
        end
        if ismember(obj.Phase,["Baseline","Position","Release"]) && ...
                time(end)-obj.PhaseStartSeconds>=obj.Plan.MaximumSetupSeconds
            obj.reject("Timed out waiting for a stable baseline, hold or release.");
        end
        stop=ismember(obj.Phase,["Complete","Rejected","Cancelled"]);
        end

        function cancel(obj)
        obj.Phase="Cancelled";
        obj.Reason="Stopped by the user; partial capture retained.";
        end

        function result = analyze(obj,run)
        result=struct('Usable',false,'Reason',obj.Reason,'Phase',obj.Phase, ...
            'BaselineRadians',obj.BaselineRadians,'CueIndex',obj.CueIndex, ...
            'ReleaseIndex',obj.ReleaseIndex,'ReleaseAngleRadians',NaN, ...
            'InitialRateRadiansPerSecond',NaN,'MaximumInitialRateRadiansPerSecond',NaN, ...
            'PositivePeakCount',0,'NegativePeakCount',0,'ReturnShiftRadians',NaN);
        if obj.Phase~="Complete", return; end
        time=signals.RunData.elapsed_time_seconds(run.t);
        angle=obj.BaselineRadians-unwrap(double(signals.RunData.primary_output(run)));
        first=obj.ReleaseIndex;
        elapsed=time(first:end)-time(first);
        decay=angle(first:end);
        % A local quadratic estimates starting velocity independently of the
        % cue. One eighth of a measured-dynamics cycle limits curvature bias.
        fitIndices=elapsed<=obj.Plan.CycleSeconds/8;
        coefficients=polyfit(elapsed(fitIndices),decay(fitIndices),2);
        speed=coefficients(2);
        releaseAngle=decay(1);
        % Allow the potential drop already observed since holding, plus one
        % target-band tolerance of initial kinetic energy. This is a gross-motion
        % screen, not proof of an unforced release or an identified gravity gain.
        speedLimit=sqrt(2*obj.Plan.GravitySeed*max(0, ...
            cos(max(0,releaseAngle-obj.Plan.BandRadians))-cos(obj.HeldAngleRadians)));
        prominence=max(obj.MovementNoiseRatio*obj.NoiseSigmaRadians,sqrt(eps));
        separation=max(1,floor(obj.Plan.CycleSeconds*obj.Plan.SampleRateHz/2));
        positive=findpeaks(decay,'MinPeakProminence',prominence,'MinPeakDistance',separation);
        negative=findpeaks(-decay,'MinPeakProminence',prominence,'MinPeakDistance',separation);
        positive=positive(positive>=prominence);
        negative=negative(negative>=prominence);
        tail=decay(elapsed>=elapsed(end)-obj.Plan.CycleSeconds);
        checks=[numel(positive)>=obj.MinimumPositivePeaks; ...
            numel(negative)>=obj.MinimumNegativePeaks;abs(speed)<=speedLimit; ...
            max(abs(decay))<=abs(releaseAngle)+obj.Plan.BandRadians; ...
            abs(median(tail))<=obj.Plan.BandRadians && diff(prctile(tail,[5 95]))<=obj.Plan.BandRadians];
        reasons=["Insufficient resolved positive peaks";"Insufficient resolved negative peaks"; ...
            "Excessive starting velocity";"Decay amplitude grew beyond release tolerance"; ...
            "Did not return to stable hanging reference"];
        result.Usable=all(checks);
        result.Reason="Accepted guided motor-off capture; no mechanical model fitted.";
        if ~result.Usable, result.Reason=strjoin(reasons(~checks),"; "); end
        result.ReleaseAngleRadians=releaseAngle;
        result.InitialRateRadiansPerSecond=speed;
        result.MaximumInitialRateRadiansPerSecond=speedLimit;
        result.PositivePeakCount=numel(positive);
        result.NegativePeakCount=numel(negative);
        result.ReturnShiftRadians=median(tail);
        end
    end
    methods (Access=private)
        function reject(obj,reason)
        obj.Phase="Rejected";
        obj.Reason=reason;
        end
    end
end
