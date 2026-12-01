classdef DcMotorPositionDeadzonePolicy < DcMotorVelocityDeadzonePolicy
    methods
        function parameters = friction_parameters(~,cfg,result)
        summary = result.Summary;
        % Reverse compensation is disabled by the forward-only actuator contract.
        parameters = single([summary.ForwardBreakawayCommand,summary.ForwardHoldCommand, ...
            0,0,summary.MinimumMeaningfulForwardOutput,0, ...
            summary.StoppedOutputThreshold,2*pi/cfg.outputs(1).encoder.countsPerRevolution]);
        end

        function seconds = recovery_seconds(obj, dynamics)
        seconds = max(recovery_seconds@DcMotorVelocityDeadzonePolicy(obj,dynamics), ...
            dynamics.TransientDecaySeconds);
        end

        function position = position_control(~)
        position = true;
        end

        function gain = response_gain(~, dynamics)
        gain = dynamics.VelocityGain;
        end

        function output = motion_output(~, raw, windowSamples)
        angle = double(signals.RunData.primary_output(raw));
        time = signals.RunData.elapsed_time_seconds(raw.t);
        assert(numel(angle)>windowSamples,'Deadzone:InsufficientMotionHistory', ...
            'The position capture must cover the motion observation window.');
        output = [zeros(windowSamples,1); ...
            (angle(windowSamples+1:end)-angle(1:end-windowSamples))./ ...
            (time(windowSamples+1:end)-time(1:end-windowSamples))];
        end

        function cfg = measurement_config(~, cfg)
        cfg.outputs = cfg.outputs(1);
        cfg.outputs.name = 'filteredAngleMotionRadPerSec';
        cfg.outputs.units = 'rad/s';
        end
    end
end
