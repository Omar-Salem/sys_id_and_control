classdef DcMotorControllerPerformance
    % Trajectory metrics from aligned, recorded MCU telemetry.
    methods (Static)
        function result=analyze(cfg,run,maximumLagSeconds,referenceVelocityLimits)
        t=double(run.TimeSeconds(:));
        y=double(run.FilteredVelocityRadPerSec(:));
        r=double(run.ReferenceRadPerSec(:));
        pwm=double(run.PwmCommand(:));
        validateattributes(t,{'double'},{'vector','finite','increasing','numel',numel(y)});
        validateattributes(y,{'double'},{'vector','finite','numel',numel(t)});
        validateattributes(r,{'double'},{'vector','finite','numel',numel(t)});
        validateattributes(pwm,{'double'},{'vector','finite','numel',numel(t)});
        validateattributes(maximumLagSeconds,{'numeric'},{'scalar','positive','finite'});
        assert(numel(t)>=2,'ControllerPerformance:InsufficientTelemetry', ...
            'At least two real MCU telemetry samples are required. The capture was saved.');
        bandFraction=cfg.controller.performance.trackingBandFraction;
        validateattributes(bandFraction,{'numeric'},{'scalar','positive','finite','<',1});
        validateattributes(referenceVelocityLimits,{'numeric'},{'vector','numel',2,'finite','increasing'});
        speedSpan=diff(referenceVelocityLimits);
        trackingTolerance=bandFraction*speedSpan;
        bounds=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        saturated=pwm<=bounds(1) | pwm>=bounds(2);
        trackingError=r-y;
        duration=t(end)-t(1);
        iae=trapz(t,abs(trackingError));
        ise=trapz(t,trackingError.^2);
        intervals=diff(t);
        weights=[intervals(1);intervals(1:end-1)+intervals(2:end);intervals(end)]/2;
        [absoluteErrors,order]=sort(abs(trackingError));
        p95=interp1([0;cumsum(weights(order))]/duration, ...
            [absoluteErrors(1);absoluteErrors],.95);
        inTolerancePercent=100*trapz(t,double(abs(trackingError)<=trackingTolerance))/duration;
        [lag,lagAtLimit]=DcMotorControllerPerformance.tracking_lag(t,r,y,maximumLagSeconds);
        result=struct('SampleCount',numel(t),'DurationSeconds',duration, ...
            'IAE',iae,'AverageAbsoluteErrorRadPerSec',iae/duration, ...
            'TrackingRmseRadPerSec',sqrt(ise/duration), ...
            'NormalizedRmsePercent',100*sqrt(ise/duration)/speedSpan, ...
            'AbsoluteErrorP95RadPerSec',p95,'InTolerancePercent',inTolerancePercent, ...
            'ReferenceVelocityLimits',referenceVelocityLimits,'TrackingToleranceRadPerSec',trackingTolerance, ...
            'TrackingLagSeconds',lag,'LagAtSearchLimit',lagAtLimit,'LagSearchMaximumSeconds',maximumLagSeconds, ...
            'TrackingBandFraction',bandFraction,'ISE',ise, ...
            'ITAE',trapz(t,(t-t(1)).*abs(trackingError)), ...
            'SaturationPercent',100*trapz(t,double(saturated))/duration, ...
            'MedianTelemetryIntervalSeconds',median(diff(t)), ...
            'MaximumTelemetryIntervalSeconds',max(diff(t)), ...
            'ReferenceChanges',nnz(diff(r)~=0));
        end
    end
    methods (Static,Access=private)
        function [lag,atLimit]=tracking_lag(t,reference,output,maximumDelay)
        % Delay-only comparison on a fixed interior; never changes tracking errors.
        interval=median(diff(t));
        time=(t(1):interval:t(end))';
        delayCount=min(floor(maximumDelay/interval),floor((numel(time)-2)/2));
        lag=NaN; atLimit=false;
        if delayCount<1, return; end
        r=interp1(t,reference,time,'previous');
        y=interp1(t,output,time,'linear');
        indices=(delayCount+1:numel(time))';
        measured=y(indices)-mean(y(indices));
        scores=nan(delayCount+1,1);
        for delay=0:delayCount
            shifted=r(indices-delay);
            shifted=shifted-mean(shifted);
            scale=norm(measured)*norm(shifted);
            if scale>0, scores(delay+1)=dot(measured,shifted)/scale; end
        end
        if any(~isfinite(scores)), return; end
        [best,index]=max(scores);
        if range(scores)<=sqrt(eps) || best<=0, return; end
        lag=(index-1)*interval;
        atLimit=index==numel(scores);
        end
    end
end
