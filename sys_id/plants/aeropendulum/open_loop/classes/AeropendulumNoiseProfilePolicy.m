classdef AeropendulumNoiseProfilePolicy < NoiseProfilePolicy
    properties (Access=private)
        Dynamics
    end
    methods
        function obj = AeropendulumNoiseProfilePolicy(dynamics)
        obj.Dynamics=dynamics;
        end

        function levels = build_input_levels(obj,cfg)
        levels=signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
            [obj.Dynamics.BaselineCommand;obj.Dynamics.StepCommand]);
        end

        function profile = build_free_profile(~,cfg,dynamics)
        fs=cfg.mcu.sampleRateHz;
        bandHz=min(max([dynamics.BandwidthHz,dynamics.BandwidthUpperConfidenceHz]),fs/2);
        settling=ceil(dynamics.SettlingTime*fs);
        window=NoiseProfilePolicy.window_sample_count(fs, bandHz);
        profile=struct('HoldSampleCount',settling+window, ...
            'SettlingSampleCount',settling,'WindowSampleCount',window);
        end
    end
end
