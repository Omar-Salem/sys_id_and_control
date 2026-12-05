classdef DcMotorPositionRangeAnalysis
    properties (Access = private)
        Config
        Protocol
        RecoverySeconds
        ObservationSamples
    end

    methods
        function obj = DcMotorPositionRangeAnalysis(~,cfg,protocol,dynamics,noise,~)
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.RecoverySeconds = max([dynamics.TransientDecaySeconds]);
        obj.ObservationSamples = min(arrayfun(@(stats) numel(stats.SteadyOutput),noise.SegmentStats));
        end

        function plan = plan(obj)
        levels = OutputRangePolicy().input_levels(obj.Config,OutputRangePolicy.InputStepFraction);
        levels = unique([0;levels;0],'stable');
        levels = [levels;0];
        samples = ceil(obj.RecoverySeconds*obj.Config.mcu.sampleRateHz)+obj.ObservationSamples;
        plan = struct('InputLevels',levels, ...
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
            'The recorded full-command excursion must resolve filtered-angle motion in each commanded direction.');
        output = double(signals.RunData.primary_output(raw));
        edges = [1;find(diff(double(raw.u))~=0)+1;numel(output)+1];
        command = zeros(numel(edges)-1,1);
        rate = command; excursion = command;
        for index = 1:numel(command)
            first = edges(index);
            last = edges(index+1)-1;
            command(index) = double(raw.u(first));
            excursion(index) = output(last)-output(first);
            indices = max(first,last-obj.ObservationSamples+1):last;
            time = signals.RunData.elapsed_time_seconds(raw.t(indices));
            coefficients = polyfit(time,output(indices),1);
            rate(index) = coefficients(1);
        end
        quantum = 2*pi/cfg.outputs(1).encoder.countsPerRevolution;
        rateResolution = quantum*cfg.mcu.sampleRateHz/obj.ObservationSamples;
        directionConsistent = all(sign(command).*rate>=-rateResolution);
        assert(directionConsistent,'PositionRange:WrongDirection', ...
            'Terminal filtered-angle motion opposes its applied command beyond encoder resolution.');
        motion.Checks.TerminalDirectionConsistent = directionConsistent;
        characterization = table(command,rate,excursion, ...
            'VariableNames',{'Command','TerminalMotionRadPerSec','ExcursionRadians'});
        disp(characterization);
        result = struct('Passed',true,'Characterization',characterization,'RawRun',raw,'Mode',"UnrestrictedRotation", ...
            'MeasuredExcursionRadians',[min(output),max(output)], ...
            'Checks',motion.Checks, ...
            'Interpretation',"Unrestricted startup-relative angle; this record measures an excursion, not finite mechanical position limits.");
        fprintf('Unrestricted position: measured %.4g to %.4g rad during finite holds.\n', ...
            result.MeasuredExcursionRadians);
        figure('Name','Position output excursion','NumberTitle','off');
        plot(signals.RunData.elapsed_time_seconds(raw.t),output);
        xlabel('Time (s)'); ylabel('Accumulated filtered angle (rad)'); grid on;
        ticks = yticks;
        yticklabels(compose('%.1f\\pi',ticks/pi));
        end
    end
end
