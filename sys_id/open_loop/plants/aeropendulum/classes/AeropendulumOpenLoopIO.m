classdef AeropendulumOpenLoopIO
    methods (Static)
        function protocol = build_protocol(cfg)
        inputDataType = core.ActuatorInput.common_input_data_type(cfg.actuators);

        if inputDataType ~= "uint16"
            error("AeropendulumOpenLoop:UnsupportedActuatorDataType", ...
                "Aeropendulum open-loop firmware currently expects uint16 actuator commands.");
        end

        if numel(cfg.actuators) ~= 1 || numel(cfg.outputs) ~= 2
            error("AeropendulumOpenLoop:InvalidChannelCount", ...
                "Aeropendulum open-loop firmware expects 1 actuator channel and 2 output channels.");
        end

        protocol = core.Firmware.build_firmware_protocol_contract( ...
            cfg.actuators, ...
            cfg.outputs);
        protocol.schemaId = hex2dec("41504F32");
        end

        function rawRun = attach_named_pitch_outputs(rawRun)
        rawRun.rawPitchRad = AeropendulumOpenLoopIO.raw_pitch_rad(rawRun);
        rawRun.pitchRad = rawRun.rawPitchRad;
        rawRun.filteredPitchRad = ...
            AeropendulumOpenLoopIO.filtered_pitch_rad(rawRun);
        end

        function rawPitchRun = raw_pitch_run(rawRun)
        rawPitchRun = rawRun;
        rawPitchRun.y = AeropendulumOpenLoopIO.raw_pitch_rad(rawRun);
        rawPitchRun = ...
            AeropendulumOpenLoopIO.attach_named_pitch_outputs(rawPitchRun);
        end

        function pitchRad = raw_pitch_rad(rawRun)
        output = rawRun.y;
        if isvector(output)
            pitchRad = output(:);
            return
        end

        if ismatrix(output) && size(output, 2) >= 1
            pitchRad = output(:, 1);
            return
        end

        pitchRad = output(:);
        end

        function pitchRad = filtered_pitch_rad(rawRun)
        output = rawRun.y;
        if ~isvector(output) && ismatrix(output) && size(output, 2) >= 2
            pitchRad = output(:, 2);
            return
        end

        pitchRad = AeropendulumOpenLoopIO.raw_pitch_rad(rawRun);
        end
    end
end
