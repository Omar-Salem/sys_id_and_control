classdef AeropendulumLocalDynamics
    % Paired local steps; startup and return are excluded from fitting.
    properties (Constant, Access=private)
        OperatingPointCount = 3
    end
    methods (Static)
        function plan=plan(cfg,map,dynamics)
        assert(map.ReferenceStable && map.Deadzone.Confirmed,'LocalDynamics:UnstableMap','A stable equilibrium map is required.');
        holds=map.Holds;
        selected=holds.Direction=="Ascending" & holds.Stable & ...
            holds.CommandUs>=map.Deadzone.BreakawayCommandUs & holds.AngleFromHangingDegrees>0 & ...
            holds.AngleFromHangingDegrees<=cfg.safeStep.maximumExcursionFromHangingDegrees;
        holds=sortrows(holds(selected,:),'CommandUs');
        [~,uniqueRows]=unique(holds.CommandUs);holds=holds(uniqueRows,:);
        assert(height(holds)>=AeropendulumLocalDynamics.OperatingPointCount+2, ...
            'LocalDynamics:InsufficientCoverage','Three interior operating points with measured neighbors are required.');
        centers=unique(round(linspace(2,height(holds)-1,AeropendulumLocalDynamics.OperatingPointCount)));
        center=repelem(holds.CommandUs(centers),2);
        angle=repelem(holds.AngleFromHangingDegrees(centers),2);
        target=reshape([holds.CommandUs(centers+1),holds.CommandUs(centers-1)].',[],1);
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(all(center>limits(1) & target>limits(1) & center<=limits(2) & target<=limits(2)), ...
            'LocalDynamics:CommandBounds','All local probe commands must be powered and within configured limits.');
        timing=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics,min(holds.CommandUs));
        plan=struct('Trials',table(angle,center,target,repmat(["Up";"Down"],numel(centers),1), ...
            'VariableNames',{'OperatingAngleDegrees','BaselineCommandUs','StepCommandUs','Direction'}), ...
            'MinimumHoldSamples',timing.SamplesPerLevel,'WindowSampleCount',timing.WindowSampleCount);
        end

        function result=run(cfg,protocol,map,dynamics,guard,path,readRun,analyze)
        plan=AeropendulumLocalDynamics.plan(cfg,map,dynamics);
        records=cell(height(plan.Trials),1);
        save(path,'cfg','plan','records');
        fprintf('Local dynamics evidence: %s\n',path);
        for trial=1:height(plan.Trials)
            spec=plan.Trials(trial,:);
            fprintf('Local dynamics %d/%d: %.1f deg, %.0f -> %.0f us (%s).\n', ...
                trial,height(plan.Trials),spec.OperatingAngleDegrees,spec.BaselineCommandUs,spec.StepCommandUs,spec.Direction);
            hanging=guard.wait(cfg,protocol);
            [raw,status,failure]=AeropendulumLocalDynamics.capture(cfg,protocol,plan,spec,hanging,readRun);
            entry=struct('RawRun',raw,'Status',status,'Dataset',[],'Fit',[], ...
                'OutputDirection',0,'Failure',struct('Identifier',"",'Message',""));
            if ~isempty(failure)
                entry.Failure=struct('Identifier',string(failure.identifier),'Message',string(failure.message));
            end
            records{trial}=entry;
            save(path,'records','-append');
            if ~isempty(failure), rethrow(failure); end
            assert(~status.Rejected,'LocalDynamics:CaptureRejected','%s Capture saved.',status.Reason);
            acquisition.RunValidator.validate_acquisition(raw,raw.requestedInput,protocol,cfg.mcu.sampleRateHz,'local dynamics');
            dataset=AeropendulumLocalDynamics.dataset(raw,spec,plan,cfg.mcu.sampleRateHz);
            entry.Dataset=dataset;
            baseline=double(signals.RunData.primary_output(dataset.RawRun));
            baseline=baseline(dataset.RawRun.t<dataset.InputTiming.StepStartTimeSeconds*signals.RunData.MicrosecondsPerSecond);
            threshold=max(sqrt(eps)*max([1;abs(baseline)]), ...
                cfg.validation.movementDiscovery.minimumResponseToNoiseRatio*signals.robust_standard_deviation(baseline(:), 1));
            entry.OutputDirection=AeropendulumOutputSanityPolicy.discover_direction( ...
                status.PoweredBaselineRadians-status.HangingBaselineRadians,threshold);
            records{trial}=entry;save(path,'records','-append');
            try
                entry.Fit=analyze(dataset);
                assert(entry.OutputDirection*entry.Fit.Gain>0,'LocalDynamics:DirectionMismatch', ...
                    'The local gain disagrees with direction observed during this capture.');
            catch fitError
                entry.Failure=struct('Identifier',string(fitError.identifier),'Message',string(fitError.message));
                records{trial}=entry;save(path,'records','-append');
                known=startsWith(string(fitError.identifier),"AeropendulumDynamics:") || ...
                    ismember(string(fitError.identifier),["SystemDynamics:StepResponseTooSmall", ...
                    "SystemDynamics:UnresolvedStepShape","SystemDynamics:StepShapeMismatch","LocalDynamics:DirectionMismatch"]);
                if ~known, rethrow(fitError); end
                fprintf('Local fit rejected: %s\n',fitError.message);
            end
            records{trial}=entry;save(path,'records','-append');
        end
        summary=plan.Trials;
        summary.ObservedOperatingAngleDegrees=cellfun(@(r) ...
            rad2deg(abs(r.Status.PoweredBaselineRadians-r.Status.HangingBaselineRadians)),records);
        summary.OperatingPointShiftDegrees=summary.ObservedOperatingAngleDegrees-summary.OperatingAngleDegrees;
        summary.OutputDirection=cellfun(@(r) r.OutputDirection,records);
        summary.Passed=cellfun(@(r) strlength(r.Failure.Identifier)==0,records);
        fields=["Gain","ActuatorTimeConstant","InputDelay","Tau","SettlingTime","BandwidthHz","BandwidthUpperConfidenceHz"];
        for field=fields
            values=nan(height(summary),1);
            for index=find(summary.Passed).', values(index)=records{index}.Fit.(field); end
            summary.(field)=values;
        end
        summary.Failure=strings(height(summary),1);
        for index=1:height(summary),summary.Failure(index)=records{index}.Failure.Message;end
        valid=summary(summary.Passed,:);
        envelope=struct('Complete',all(summary.Passed),'StartupSettlingTimeSeconds',dynamics.SettlingTime, ...
            'StartupBandwidthHz',dynamics.BandwidthHz,'MinimumBandwidthHz',NaN, ...
            'MaximumBandwidthUpperConfidenceHz',NaN,'MaximumSettlingTimeSeconds',NaN,'MaximumTauSeconds',NaN,'SettlingTimeRatioToStartup',NaN);
        if ~isempty(valid)
            envelope.MinimumBandwidthHz=min(valid.BandwidthHz);
            envelope.MaximumBandwidthUpperConfidenceHz=max(valid.BandwidthUpperConfidenceHz);
            envelope.MaximumSettlingTimeSeconds=max(valid.SettlingTime);
            envelope.MaximumTauSeconds=max(valid.Tau);
            envelope.SettlingTimeRatioToStartup=envelope.MaximumSettlingTimeSeconds/dynamics.SettlingTime;
        end
        reportPath=replace(string(path),'.mat','.csv');
        writetable(summary,reportPath);
        result=struct('ReportPath',reportPath,'Plan',plan,'Records',{records},'Summary',summary,'Envelope',envelope,'Passed',envelope.Complete);
        save(path,'result','-append');
        fprintf('Local dynamics envelope complete: %d. Saved report: %s\n',result.Passed,reportPath);disp(summary);
        fprintf('Measured bandwidth %.3f Hz to upper confidence bound %.3f Hz; longest settling %.3f s.\n', ...
            envelope.MinimumBandwidthHz,envelope.MaximumBandwidthUpperConfidenceHz,envelope.MaximumSettlingTimeSeconds);
        end
    end
    methods (Static, Access=private)
        function dataset=dataset(raw,spec,plan,fs)
        [levels,starts,ends]=signals.StaircaseInput.observed(raw.u(:,1),1);
        assert(numel(levels)==4 && levels(2)==spec.BaselineCommandUs && levels(3)==spec.StepCommandUs, ...
            'LocalDynamics:CommandSequence','Expected motor-off, powered baseline, probe, and motor-off holds.');
        baselineCount=AeropendulumEquilibriumMap.settings().settledWindowCount*plan.WindowSampleCount;
        first=starts(3)-baselineCount;last=ends(3);
        assert(first>=starts(2),'LocalDynamics:ShortBaseline','A complete settled powered baseline is required.');
        indices=first:last;
        cropped=struct('t',double(raw.t(indices))-double(raw.t(first)), ...
            'u',raw.u(indices,:),'y',raw.y(indices,:), ...
            'HangingBaselineRadians',raw.HangingBaselineRadians);
        start=(double(raw.t(starts(3)))-double(raw.t(first)))/signals.RunData.MicrosecondsPerSecond;
        duration=(last-starts(3)+1)/fs;
        dataset=struct('RawRun',cropped,'BaselineCommand',spec.BaselineCommandUs, ...
            'StepCommand',spec.StepCommandUs,'CommandDelta',spec.StepCommandUs-spec.BaselineCommandUs, ...
            'SampleTimeSeconds',1/fs,'InputTiming',struct('StepStartTimeSeconds',start, ...
            'StepDurationSeconds',duration,'TotalDurationSeconds',start+duration));
        end

        function [raw,status,failure]=capture(cfg,protocol,plan,spec,hanging,readRun)
        fs=cfg.mcu.sampleRateHz;settings=AeropendulumEquilibriumMap.settings();
        off=double(signals.ActuatorInput.lower_limit(cfg.actuators));
        lead=ceil(fs/2);prime=max([lead,protocol.initialCommandPrimeCount,protocol.preResponseCommandSampleCount]);
        budget=max(plan.MinimumHoldSamples,ceil(cfg.validation.movementDiscovery.maximumRestWaitSeconds*fs));
        maximum=4*(budget+prime+lead);
        current=off;phase="Baseline";processed=0;lastChange=1;threshold=NaN;failure=[];raw=[];
        status=struct('Rejected',false,'Reason',"",'HangingBaselineRadians',hanging,'PoweredBaselineRadians',NaN);
        try
            raw=readRun(cfg.mcu,protocol,off,maximum,lead,@command,@observe,@(~) off, ...
                'aeropendulum paired local dynamics',@(~,~) [],CloseOnStop=true);
            raw.HangingBaselineRadians=hanging;
        catch captureError
            failure=captureError;
        end
            function value=command(~)
                value=current;
            end
            function stop=observe(run)
                stop=false;n=numel(run.t);
                if n<=processed, return; end
                raw=run;
                output=double(signals.RunData.primary_output(run));fresh=output(processed+1:n);processed=n;
                if any(~isfinite(fresh)) || any(abs(fresh-status.HangingBaselineRadians)>=deg2rad(cfg.controller.maximumAngleDegrees))
                    status.Rejected=true;status.Reason="Filtered angle protection stopped local probing";stop=true;return
                end
                changed=find(diff(double(run.u(:,1)))~=0,1,'last');
                if ~isempty(changed),lastChange=changed+1;end
                count=n-lastChange+1;
                width=plan.WindowSampleCount;windowCount=settings.settledWindowCount*width;
                minimum=plan.MinimumHoldSamples;
                if phase=="Baseline",minimum=max(windowCount,ceil(AeropendulumBaselineGuard.ObservationSeconds*fs));end
                if double(run.u(end,1))~=current || count<minimum,return;end
                values=output(n-windowCount+1:n);
                stats=PlateauAnalysis.summarize(reshape(values,width,settings.settledWindowCount));
                full=PlateauAnalysis.summarize(values);
                if phase=="Baseline" || phase=="Return"
                    tolerance=deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees);
                else
                    tolerance=max(threshold,cfg.validation.movementDiscovery.minimumResponseToNoiseRatio*median(stats.DetrendedSigma));
                end
                stable=max(stats.DriftSpan)<=tolerance && range(stats.Mean)<=tolerance && full.Span<=tolerance;
                if phase=="Return",stable=stable && all(abs(stats.Median-status.HangingBaselineRadians)<=tolerance);end
                if ~stable
                    if count<budget,return;end
                    status.Rejected=true;status.Reason="Local hold failed to settle within the observation budget";stop=true;return
                end
                switch phase
                    case "Baseline"
                        status.HangingBaselineRadians=median(values);
                        limits=AeropendulumEquilibriumMap.baseline_limits(cfg,values);threshold=limits.MovementThresholdRadians;
                        current=spec.BaselineCommandUs;phase="Prepare";
                    case "Prepare"
                        status.PoweredBaselineRadians=median(values);
                        if abs(status.PoweredBaselineRadians-status.HangingBaselineRadians)>deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees)
                            status.Rejected=true;status.Reason="Powered baseline exceeds the mapped excursion envelope";stop=true;return
                        end
                        current=spec.StepCommandUs;phase="Probe";
                    case "Probe"
                        current=off;phase="Return";
                    case "Return"
                        stop=true;
                end
            end
        end
    end
end
