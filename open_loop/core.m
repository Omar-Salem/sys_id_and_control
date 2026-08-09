classdef core
    methods (Static)
        function cfg = build_cfg()
        cfg = core.ProjectConfig.build_cfg();
        end

        function protocol = build_firmware_protocol_contract(actuatorCfg)
        protocol = core.Firmware.build_firmware_protocol_contract(actuatorCfg);
        end

        function rawRun = acquire_raw_run(cfg, protocol, appliedInput, runName)
        rawRun = core.RunAcquisition.acquire_raw_run(cfg, protocol, appliedInput, runName);
        end

        function rawRun = acquire_validated_run(cfg, protocol, appliedInput, runName)
        rawRun = core.RunAcquisition.acquire_validated_run(cfg, protocol, appliedInput, runName);
        end

        function tSeconds = elapsed_time_seconds(tRaw)
        tRaw = double(tRaw(:));
        if isempty(tRaw)
            error("SYSID:EmptyTimestampVector", ...
                "Hardware run returned no timestamp samples.");
        end

        tSeconds = (tRaw - tRaw(1)) * 1e-6;
        end

        function inputSpan = calculate_actuator_input_span(actuatorCfg)
        inputSpan = core.ActuatorInput.calculate_actuator_input_span(actuatorCfg);
        end

        function inputValues = cast_actuator_input_values(actuatorCfg, inputValues)
        inputValues = core.ActuatorInput.cast_actuator_input_values(actuatorCfg, inputValues);
        end

        function validate_finite_vector(values, fieldName, runName)
        core.RunValidator.validate_finite_vector(values, fieldName, runName);
        end

        function validate_output_sanity(rawRun, runName, acceptanceMargin)
        core.RunValidator.validate_output_sanity(rawRun, runName, acceptanceMargin);
        end

        function ratio = calculate_safe_ratio(numerator, denominator)
        ratio = nan(size(numerator));
        validMask = isfinite(numerator) & isfinite(denominator) & denominator ~= 0;
        ratio(validMask) = numerator(validMask) ./ denominator(validMask);
        end

        function endpointText = describe_mcu_endpoint(mcu)
        endpointText = core.Firmware.describe_mcu_endpoint(mcu);
        end
    end

end
