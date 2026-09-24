classdef ActuatorLimits
    methods (Static)
        function cfg = resolve(cfg)
        actuatorCfg = cfg.actuators;
        resolvedActuatorCfg = config.ActuatorLimits.resolve_single(actuatorCfg(1));
        for actuatorIndex = 2:numel(actuatorCfg)
            resolvedActuatorCfg(actuatorIndex) = ...
                config.ActuatorLimits.resolve_single(actuatorCfg(actuatorIndex));
        end
        cfg.actuators = resolvedActuatorCfg;
        end
    end

    methods (Static, Access = private)
        function actuatorCfg = resolve_single(actuatorCfg)
        hasOperatingLimitPercent = config.ActuatorLimits.struct_has_member( ...
            actuatorCfg, "operatingLimitPercent");
        hasLowerLimit = config.ActuatorLimits.struct_has_member( ...
            actuatorCfg, "lowerLimit");
        hasUpperLimit = config.ActuatorLimits.struct_has_member( ...
            actuatorCfg, "upperLimit");

        if hasOperatingLimitPercent && (hasLowerLimit || hasUpperLimit)
            error("SYSID:AmbiguousActuatorLimits", ...
                "Use actuator.operatingLimitPercent or explicit actuator limits, not both.");
        end
        config.ActuatorLimits.validate_full_scale_span(actuatorCfg);

        if ~hasOperatingLimitPercent
            if hasLowerLimit || hasUpperLimit
                config.ActuatorLimits.validate_explicit_limits( ...
                    actuatorCfg, hasLowerLimit, hasUpperLimit);
                return
            end
            actuatorCfg.lowerLimit = actuatorCfg.fullScaleLowerLimit;
            actuatorCfg.upperLimit = actuatorCfg.fullScaleUpperLimit;
            return
        end

        operatingScale = config.ActuatorLimits.validated_operating_scale(actuatorCfg);
        [lowerLimit, upperLimit] = config.ActuatorLimits.calculate_limits( ...
            actuatorCfg.fullScaleLowerLimit, ...
            actuatorCfg.fullScaleUpperLimit, operatingScale);
        actuatorCfg.lowerLimit = config.ActuatorLimits.round_integer_limit_if_needed( ...
            lowerLimit, actuatorCfg.dataType);
        actuatorCfg.upperLimit = config.ActuatorLimits.round_integer_limit_if_needed( ...
            upperLimit, actuatorCfg.dataType);
        end

        function validate_full_scale_span(actuatorCfg)
        requiredFields = ["fullScaleLowerLimit"; "fullScaleUpperLimit"];
        for fieldIndex = 1:numel(requiredFields)
            if ~config.ActuatorLimits.struct_has_member( ...
                    actuatorCfg, requiredFields(fieldIndex))
                error("SYSID:MissingActuatorFullScaleLimit", ...
                    "actuators[].%s is required to derive actuator input limits.", ...
                    requiredFields(fieldIndex));
            end
        end
        if actuatorCfg.fullScaleUpperLimit <= actuatorCfg.fullScaleLowerLimit
            error("SYSID:UnsupportedActuatorOperatingLimitPercent", ...
                "actuators[].fullScaleUpperLimit must be greater than fullScaleLowerLimit.");
        end
        end

        function validate_explicit_limits(actuatorCfg, hasLowerLimit, hasUpperLimit)
        if ~(hasLowerLimit && hasUpperLimit)
            error("SYSID:IncompleteActuatorLimits", ...
                "Use both actuators[].lowerLimit and actuators[].upperLimit, or neither.");
        end
        if actuatorCfg.upperLimit < actuatorCfg.lowerLimit
            error("SYSID:InvalidActuatorLimits", ...
                "actuators[].upperLimit must be greater than or equal to actuators[].lowerLimit.");
        end
        if actuatorCfg.lowerLimit < actuatorCfg.fullScaleLowerLimit || ...
                actuatorCfg.upperLimit > actuatorCfg.fullScaleUpperLimit
            error("SYSID:InvalidActuatorLimits", ...
                "Explicit actuator limits must be inside the full-scale actuator range.");
        end
        end

        function operatingScale = validated_operating_scale(actuatorCfg)
        operatingLimitPercent = actuatorCfg.operatingLimitPercent;
        if ~isnumeric(operatingLimitPercent) || ...
                ~isscalar(operatingLimitPercent) || ...
                ~isfinite(operatingLimitPercent) || ...
                operatingLimitPercent <= 0 || ...
                operatingLimitPercent > 100
            error("SYSID:InvalidActuatorOperatingLimitPercent", ...
                "actuators[].operatingLimitPercent must be finite and inside (0, 100].");
        end
        operatingScale = operatingLimitPercent / 100;
        end

        function [lowerLimit, upperLimit] = calculate_limits( ...
                fullScaleLowerLimit, fullScaleUpperLimit, operatingScale)
        if config.ActuatorLimits.is_symmetric_signed_range( ...
                fullScaleLowerLimit, fullScaleUpperLimit)
            lowerLimit = fullScaleLowerLimit * operatingScale;
            upperLimit = fullScaleUpperLimit * operatingScale;
            return
        end
        lowerLimit = fullScaleLowerLimit;
        upperLimit = fullScaleLowerLimit + ...
            (fullScaleUpperLimit - fullScaleLowerLimit) * operatingScale;
        end

        function tf = is_symmetric_signed_range( ...
                fullScaleLowerLimit, fullScaleUpperLimit)
        fullScaleTolerance = 1.0e-9;
        tf = fullScaleLowerLimit < 0 && ...
            fullScaleUpperLimit > 0 && ...
            abs(fullScaleLowerLimit + fullScaleUpperLimit) <= fullScaleTolerance;
        end

        function limit = round_integer_limit_if_needed(limit, dataType)
        inputDataType = signals.InputDataType.canonical_input_data_type(dataType);
        integerDataTypes = [
            "uint8"
            "uint16"
            "uint32"
            "int8"
            "int16"
            "int32"
        ];
        if any(inputDataType == integerDataTypes)
            limit = round(limit);
        end
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end
    end
end
