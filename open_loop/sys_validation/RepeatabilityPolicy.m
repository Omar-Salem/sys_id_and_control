classdef (Abstract) RepeatabilityPolicy
    methods (Abstract)
        activeInput = active_input(obj, cfg, tSeconds, systemDynamics, sampleRateHz)
        resetCommand = reset_command(obj, cfg)
    end
end
