classdef DcMotorPositionRangeAnalysis
    properties (Access = private)
        Config
        Protocol
        RecoverySeconds
    end

    methods
        function obj = DcMotorPositionRangeAnalysis(~,cfg,protocol,dynamics,~,~)
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.RecoverySeconds = max([dynamics.TransientDecaySeconds]);
        end

        function plan = plan(obj)
        limits = signals.ActuatorInput.configured_input_limits(obj.Config.actuators);
        samples = ceil(obj.RecoverySeconds*obj.Config.mcu.sampleRateHz);
        plan = struct('InputLevels',[limits(1);0;limits(2);0], ...
            'MinimumHoldSampleCount',samples,'MaximumHoldSampleCount',samples, ...
            'HoldDescription',"finite motion observation");
        end

        function check = assess_hold(obj,values)
        plan = obj.plan();
        finite = all(isfinite(values));
        check = struct('Passed',finite && numel(values)>=plan.MinimumHoldSampleCount, ...
            'TimedOut',~finite);
        end

        function result = analyze(obj,raw)
        cfg = obj.Config;
        acquisition.RunValidator.validate_acquisition(raw,raw.u,obj.Protocol,cfg.mcu.sampleRateHz,"position excursion");
        acquisition.RunValidator.validate_output_sanity(raw,"position excursion",cfg,1);
        motion = DcMotorPositionPolicy.analyze_sanity(cfg,raw);
        assert(motion.Passed,'PositionRange:MotionNotResolved', ...
            'The recorded full-command excursion must resolve filtered angle motion in both directions.');
        output = double(signals.RunData.primary_output(raw));
        result = struct('Passed',true,'RawRun',raw,'Mode',"UnrestrictedRotation", ...
            'MeasuredExcursionRadians',[min(output),max(output)], ...
            'Checks',motion.Checks, ...
            'Interpretation',"Unrestricted startup-relative angle; this record measures an excursion, not finite mechanical position limits.");
        fprintf('Unrestricted position: measured %.4g to %.4g rad during finite holds.\n', ...
            result.MeasuredExcursionRadians);
        figure('Name','Position output excursion','NumberTitle','off');
        plot(signals.RunData.elapsed_time_seconds(raw.t),output);
        xlabel('Time (s)'); ylabel('Filtered angle from startup (rad)'); grid on;
        end
    end
end
