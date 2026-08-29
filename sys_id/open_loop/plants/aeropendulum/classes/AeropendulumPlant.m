classdef AeropendulumPlant
    properties (Constant, Access = private)
        HorizonCutoffAngleRad = 0.083
    end

    methods (Static)
        function cfg = build_cfg(configPath)
        cfg = core.ProjectConfig.build_cfg(configPath);
        cfg = AeropendulumPlant.apply_output_sanity(cfg);
        end

        function cfg = apply_output_sanity(cfg)
        cfg.output.sanity.isolatedSpikeJumpFloor = ...
            AeropendulumPlant.isolated_spike_jump_floor();
        end

        function spikeFloor = isolated_spike_jump_floor()
        spikeFloor = abs(AeropendulumPlant.HorizonCutoffAngleRad);
        end
    end
end
